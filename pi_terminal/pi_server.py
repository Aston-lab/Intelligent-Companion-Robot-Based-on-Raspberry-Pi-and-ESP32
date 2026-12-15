"""
树莓派 Web 终端控制服务

你要改命令时，主要只改下面的 TERMINAL_BUTTONS。

这个程序的目标：
- Windows 网页像一个“有限命令终端”。
- 网页上每个按钮对应一条你预先写好的树莓派终端命令。
- 点击按钮后，树莓派就执行这条命令，并把 stdout / stderr 返回给网页。
- 可以运行 demo 文件夹内的程序，也可以运行其他路径下的程序。
"""

from flask import Flask, jsonify, request, send_from_directory
from flask_cors import CORS
import logging
import os
import pty
import signal
import subprocess
import threading


# ============================================================
# 1. 服务配置：一般不用改
# ============================================================

HOST = "0.0.0.0"
PORT = 5000

# 当前 pi_server.py 所在目录，例如 /home/asdun/demo
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# 保存长期运行的交互会话，例如 camera.py
# value: {process, master_fd, output, lock}
RUNNING_PROCESSES = {}


# ============================================================
# 2. 按钮命令配置：你以后主要改这里
# ============================================================

"""
TERMINAL_BUTTONS 是网页上的按钮列表。

每一个按钮都是一个字典：

{
    "id": "按钮唯一名字，英文，不要重复",
    "label": "网页按钮显示的中文名",
    "command": "树莓派真正执行的终端命令",
    "cwd": "命令在哪个目录执行",
    "mode": "run 或 start"
}

mode 有两种：

1. "run"
   适合短命令，会等待命令执行结束，然后把结果返回网页。
   例如：mkdir、ls、uname、python3 短脚本。

2. "start"
   适合长期运行的程序，不等待它结束。
   例如：camera.py、机器人主程序、持续采集程序。

cwd 可以写：
- BASE_DIR：表示 /home/asdun/demo
- "/home/asdun"：表示其他目录
- "/home/asdun/other_project"：表示其他项目目录

运行 demo 外面的程序示例：
{
    "id": "run_other_program",
    "label": "运行其他目录程序",
    "command": "python3 /home/asdun/other_project/main.py",
    "cwd": "/home/asdun/other_project",
    "mode": "start"
}

重启树莓派示例：
{
    "id": "reboot_pi",
    "label": "重启树莓派",
    "command": "sudo reboot",
    "cwd": BASE_DIR,
    "mode": "start"
}

注意：sudo reboot 如果需要密码，就需要你额外配置 sudo 免密。
"""
TERMINAL_BUTTONS = [
    {
        "id": "run_rpi_turbo",
        "label": "RPi Turbo 智能识别",
        "command": "./scripts/run_rpi_turbo.sh",
        "cwd": os.path.join(BASE_DIR, "..", "raspberry_pi"),
        "mode": "start",
    },
    {
        "id": "run_fall_detect",
        "label": "智能跌倒检测",
        "command": "./build/fall_detect",
        "cwd": os.path.join(BASE_DIR, "..", "fall_detection"),
        "mode": "start",
    },
]


# ============================================================
# 3. Flask 初始化：不用改
# ============================================================

app = Flask(__name__)
CORS(app)

# 网页会定时读取程序输出。关闭 Werkzeug 的普通访问日志，避免树莓派终端刷屏。
logging.getLogger("werkzeug").setLevel(logging.WARNING)


# ============================================================
# 4. 工具函数：一般不用改
# ============================================================

def get_button(button_id):
    """根据按钮 id 找到对应命令配置。"""
    for button in TERMINAL_BUTTONS:
        if button["id"] == button_id:
            return button
    return None


def build_process_env():
    """
    给子进程准备环境变量。

    DISPLAY / XDG_RUNTIME_DIR 对 cv2.imshow 这类图形窗口程序很重要。
    如果你的树莓派桌面是 :0.0，可以把 :0 改成 :0.0。
    """
    env = os.environ.copy()
    env.setdefault("DISPLAY", ":0")
    env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    return env


def public_button_info(button):
    """返回给网页看的按钮信息。"""
    return {
        "id": button["id"],
        "label": button["label"],
        "command": button["command"],
        "cwd": button["cwd"],
        "mode": button["mode"],
        "running": is_process_running(button["id"]),
    }


def is_process_running(button_id):
    """判断某个 start 模式按钮启动的程序是否还在运行。"""
    session = RUNNING_PROCESSES.get(button_id)
    return session is not None and session["process"].poll() is None


def read_process_output(session):
    """后台读取伪终端输出，供网页轮询。"""
    try:
        while True:
            chunk = os.read(session["master_fd"], 4096)
            if not chunk:
                break
            text = chunk.decode("utf-8", errors="replace")
            with session["lock"]:
                session["output"] += text
    except OSError:
        # Linux PTY 在从端关闭时通常以 EIO 表示读取结束。
        pass
    finally:
        try:
            os.close(session["master_fd"])
        except OSError:
            pass


def run_short_command(button):
    """执行短命令，等待结束，然后返回 stdout/stderr。"""
    result = subprocess.run(
        button["command"],
        cwd=button["cwd"],
        env=build_process_env(),
        shell=True,
        executable="/bin/bash",
        text=True,
        capture_output=True,
        timeout=30,
    )

    return {
        "ok": result.returncode == 0,
        "button": public_button_info(button),
        "returncode": result.returncode,
        "stdout": result.stdout,
        "stderr": result.stderr,
    }


def start_long_command(button):
    """启动长期运行的命令，不等待结束。"""
    button_id = button["id"]

    if is_process_running(button_id):
        process = RUNNING_PROCESSES[button_id]["process"]
        return {
            "ok": True,
            "message": "process is already running",
            "button": public_button_info(button),
            "pid": process.pid,
        }

    master_fd, slave_fd = pty.openpty()
    try:
        process = subprocess.Popen(
            button["command"],
            cwd=button["cwd"],
            env=build_process_env(),
            shell=True,
            executable="/bin/bash",
            stdin=slave_fd,
            stdout=slave_fd,
            stderr=slave_fd,
            start_new_session=True,
            close_fds=True,
        )
    finally:
        os.close(slave_fd)

    session = {
        "process": process,
        "master_fd": master_fd,
        "output": "",
        "lock": threading.Lock(),
    }
    RUNNING_PROCESSES[button_id] = session
    threading.Thread(
        target=read_process_output,
        args=(session,),
        daemon=True,
    ).start()

    return {
        "ok": True,
        "message": "process started",
        "button": public_button_info(button),
        "pid": process.pid,
    }


def stop_process(button_id):
    """停止某个 start 模式按钮启动的程序。"""
    session = RUNNING_PROCESSES.get(button_id)

    if session is None or session["process"].poll() is not None:
        RUNNING_PROCESSES.pop(button_id, None)
        return {
            "ok": True,
            "message": "process is not running",
            "button_id": button_id,
        }

    process = session["process"]
    pid = process.pid
    os.killpg(os.getpgid(pid), signal.SIGTERM)
    process.wait(timeout=5)
    RUNNING_PROCESSES.pop(button_id, None)

    return {
        "ok": True,
        "message": "process stopped",
        "button_id": button_id,
        "pid": pid,
    }


def send_process_input(button_id, text):
    """把网页输入写入指定的交互进程。"""
    session = RUNNING_PROCESSES.get(button_id)
    if session is None or session["process"].poll() is not None:
        raise RuntimeError("process is not running")

    os.write(session["master_fd"], text.encode("utf-8"))


def get_process_output(button_id, offset):
    """从 offset 开始返回新增输出，避免网页重复显示。"""
    session = RUNNING_PROCESSES.get(button_id)
    if session is None:
        return {"text": "", "next_offset": offset, "running": False}

    with session["lock"]:
        full_output = session["output"]

    safe_offset = max(0, min(offset, len(full_output)))
    return {
        "text": full_output[safe_offset:],
        "next_offset": len(full_output),
        "running": session["process"].poll() is None,
        "returncode": session["process"].poll(),
    }


# ============================================================
# 5. Web 接口：网页调用这里
# ============================================================

@app.route("/", methods=["GET"])
def console_page():
    """提供可嵌入主控制台的树莓派 Web 控制页面。"""
    return send_from_directory(BASE_DIR, "index.html")


@app.route("/health", methods=["GET", "POST"])
def health():
    """连接测试。"""
    return jsonify({
        "ok": True,
        "message": "Raspberry Pi web terminal server is running",
        "base_dir": BASE_DIR,
    })


@app.route("/buttons", methods=["GET"])
def list_buttons():
    """网页启动时读取按钮列表。"""
    return jsonify({
        "ok": True,
        "buttons": [public_button_info(button) for button in TERMINAL_BUTTONS],
    })


@app.route("/run-button", methods=["POST"])
def run_button():
    """执行某个按钮对应的终端命令。"""
    data = request.get_json(silent=True) or {}
    button_id = data.get("id")
    button = get_button(button_id)

    if button is None:
        return jsonify({
            "ok": False,
            "message": "unknown button id",
            "id": button_id,
        }), 404

    try:
        if button["mode"] == "start":
            return jsonify(start_long_command(button))

        return jsonify(run_short_command(button))
    except Exception as error:
        return jsonify({
            "ok": False,
            "message": "failed to run button command",
            "id": button_id,
            "error": str(error),
        }), 500


@app.route("/stop-button", methods=["POST"])
def stop_button():
    """停止某个 start 模式按钮启动的程序。"""
    data = request.get_json(silent=True) or {}
    button_id = data.get("id")

    try:
        return jsonify(stop_process(button_id))
    except Exception as error:
        return jsonify({
            "ok": False,
            "message": "failed to stop process",
            "id": button_id,
            "error": str(error),
        }), 500


@app.route("/process-input", methods=["POST"])
def process_input():
    """向正在运行的 start 模式程序发送一行输入。"""
    data = request.get_json(silent=True) or {}
    button_id = data.get("id")
    text = str(data.get("text", ""))

    try:
        # 模拟用户在终端输入后按 Enter。
        send_process_input(button_id, text + "\n")
        return jsonify({"ok": True, "id": button_id})
    except Exception as error:
        return jsonify({"ok": False, "message": str(error)}), 409


@app.route("/process-output", methods=["GET"])
def process_output():
    """读取交互程序从指定位置开始产生的新输出。"""
    button_id = request.args.get("id", "")
    try:
        offset = int(request.args.get("offset", "0"))
    except ValueError:
        offset = 0
    return jsonify({"ok": True, "id": button_id, **get_process_output(button_id, offset)})


@app.route("/status", methods=["GET"])
def status():
    """查看所有按钮对应程序的运行状态。"""
    return jsonify({
        "ok": True,
        "buttons": [public_button_info(button) for button in TERMINAL_BUTTONS],
    })


# ============================================================
# 6. 程序入口
# ============================================================

if __name__ == "__main__":
    app.run(host=HOST, port=PORT)
