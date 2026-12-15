# 基于树莓派与 ESP32 的智能陪伴机器人

电子综合课程设计 · Intelligent Companion Robot Based on Raspberry Pi and ESP32

机器人使用 ESP32-S3 处理语音交互、舵机与底盘控制，并采集温湿度和电池数据。树莓派负责摄像头采集、人脸与表情识别，也可以单独运行视觉跌倒检测。FastAPI 平台汇总设备状态、对话和告警，提供网页仪表盘与设备控制接口。

**首次体验**可以先在电脑上启动平台，查看页面和接口。接入硬件时，先验证单个设备的数据上报，再开启其余模块。

```mermaid
flowchart LR
    R["ESP32-S3 机器人"] -->|对话、温湿度、电量| P["FastAPI 平台"]
    V["树莓派视觉程序"] <-->|图像与推理结果| G["可选 GPU 推理服务"]
    V <-->|状态与命令| P
    G -->|识别事件| P
    F["视觉跌倒检测"] -->|告警与图片| P
    T["CSI 发送端"] -->|Wi-Fi| C["CSI 接收端"]
    C <-->|状态、模板与命令| P
    P <-->|REST 与 WebSocket| W["浏览器仪表盘"]
```

## 从哪里开始

| 目录 | 用途 |
| --- | --- |
| [firmware/robot](firmware/robot/) | 主固件，基于小智 ESP32，集成运动控制、超声波测距、DHT11、INA226 与平台上报 |
| [raspberry_pi](raspberry_pi/README.md) | 树莓派识别程序、模型转换工具与启动脚本 |
| [平台服务](raspberry_pi/platform_server/README.md) · [推理服务](raspberry_pi/cloud_server/README.md) | 网页、SQLite 数据存储、设备接口与可选的远程人脸推理 |
| [fall_detection](fall_detection/) | OpenCV 跌倒检测，含本地模型与可选的 [PC 姿态服务](fall_detection/pc_pose_server/README.md) |
| [pi_terminal](pi_terminal/) | 树莓派端的 Flask 控制服务、独立控制台与摄像头示例 |
| [csi](csi/) | Wi-Fi CSI 发送端、接收端、数据分析脚本与独立模板服务 |
| [firmware/sensors](firmware/sensors/) · [experiments](experiments/) | 独立传感器固件与电池单项实验，便于分模块调试 |

## 1. 在电脑上启动平台

以下各节的命令均从仓库根目录开始。建议使用 Python 3.11 或 3.12。Windows PowerShell 可直接运行项目脚本，它会创建虚拟环境并安装依赖。

```powershell
cd raspberry_pi
.\scripts\run_platform_server.ps1 -UseVenv -HostName 127.0.0.1
```

Linux 或 macOS 可运行以下命令。

```bash
cd raspberry_pi/platform_server
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m uvicorn app:app --host 127.0.0.1 --port 9000
```

打开 [首页](http://127.0.0.1:9000/) 或 [仪表盘](http://127.0.0.1:9000/dashboard)，通过 [健康检查](http://127.0.0.1:9000/health) 确认服务响应。设备上线后，仪表盘会显示上报的数据。[树莓派控制台](http://127.0.0.1:9000/pi-console) 还需要第 4 节的终端服务。

局域网联调时，将监听地址改为 `0.0.0.0`，设备端使用电脑的局域网地址，例如 `http://192.168.1.20:9000`。将各模块的 `platform.example` 等示例主机名替换为实际地址。平台默认关闭设备鉴权，部署到公网前请配置设备令牌和管理员令牌，参见 [部署说明](raspberry_pi/deploy/platform_server/README.md) 和 [环境变量模板](raspberry_pi/deploy/platform_server/platform.env.example)。

## 2. 编译 ESP32-S3 主固件

使用 **ESP-IDF 5.5.2 或更高版本**。在已加载 ESP-IDF 的终端执行以下命令。

```bash
cd firmware/robot
idf.py set-target esp32s3
idf.py menuconfig
```

在板型选项中选择 **Bread Compact ESP32 DevKit With Servo**，对应 `CONFIG_BOARD_TYPE_BREAD_COMPACT_WIFI_WITH_SERVO`。合并版配置使用 SSD1306 128×32。请按实际硬件核对 [板级配置](firmware/robot/main/boards/bread-compact-wifi-with-servo/config.h)。

| 功能 | GPIO |
| --- | --- |
| DHT11 数据 | 10 |
| INA226 SDA / SCL | 13 / 38 |
| 超声波 TRIG / ECHO | 11 / 12 |
| 头部、左臂、右臂舵机 | 18 / 8 / 9 |
| OLED SDA / SCL | 41 / 42 |

同一块主板使用三个逻辑设备 ID。将下表中的地址和 `REPLACE_WITH_…` 占位符改为本地配置，开启鉴权后令牌应与平台逐项匹配。

| 设备 ID | 上报接口 | 配置位置 |
| --- | --- | --- |
| `xiaozhi-mcp` | `/api/events/conversation` | [application.cc](firmware/robot/main/application.cc) |
| `esp32-01` | `/api/telemetry` | [config.h](firmware/robot/main/boards/bread-compact-wifi-with-servo/config.h) 中的 CARE_TELEMETRY 配置 |
| `battery-01` | `/api/telemetry` | 同一文件中的 CARE_BATTERY 配置 |

在主固件目录继续执行 `idf.py build`，接入板卡后运行 `idf.py -p PORT flash monitor`，将 `PORT` 换成实际串口。配网和语音服务设置见 [小智固件说明](firmware/robot/README_zh.md)。

## 3. 运行树莓派视觉程序

安装 OpenCV、SQLite、GStreamer、libcurl 和 NCNN 开发依赖。人脸识别与表情模型需按 [模型说明](raspberry_pi/models/README.md) 另行准备。复制配置后，填写摄像头参数、模型路径、推理服务地址与平台令牌。

```bash
cd raspberry_pi
cp config/app.example.yaml config/app.yaml
cmake -S . -B build_rpi -DCMAKE_BUILD_TYPE=Release
cmake --build build_rpi -j4
./build_rpi/asdun_access
```

首次使用可从程序菜单录入人脸，再进入实时识别。使用远程推理时，按 [推理服务说明](raspberry_pi/cloud_server/README.md) 配置 `cloud_server/config.yaml`。人脸推理和 PC 姿态服务默认都使用 8000 端口，同机运行时需为其中一个改端口，并同步修改客户端地址。

## 4. 跌倒检测与树莓派控制台

视觉跌倒检测需要 C++17 和含 DNN 模块的 OpenCV。需要远程姿态推理或告警上传时，请在运行 CMake 前安装 libcurl 开发包。检查 [app.yaml](fall_detection/config/app.yaml) 中的摄像头、模型路径、告警地址和令牌。仅在本地调试时可将 `fall_alert_enabled` 设为 `false`。

```bash
cd fall_detection
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/fall_detect
```

控制台使用 Linux 的 PTY。在树莓派的 Python 虚拟环境中安装 `flask flask-cors`，从仓库根目录执行 `python3 pi_terminal/pi_server.py`。将平台环境变量 `ASDUN_PI_TERMINAL_URL` 设置为树莓派的实际地址（端口 5000），再启动平台。控制台可启动本机程序，请仅在可信网络中开放。两个视觉程序共用同一摄像头时应分开运行。

## 5. Wi-Fi CSI 实验

[发送端](csi/transmitter/main/main.c) 和 [接收端](csi/receiver/main/main.c) 是两个独立 ESP-IDF 工程。统一配置 `TX_AP_SSID` 和 `TX_AP_PASS`，再核对发送端热点凭据、UDP 目标地址与接收端平台地址。分别进入 `csi/transmitter` 和 `csi/receiver`，按各自开发板选择目标并编译。平台已包含模板接口，[cloud_server.py](csi/cloud_server.py) 可用于单独调试。

## 版本与来源

主工程采用集成机器人控制和传感器上报的合并版。需要查看原版 ESP32 树莓派相机桥接、LED 控制代码或早期网页草稿时，可访问 [整理前的项目快照](https://github.com/Aston-lab/Intelligent-Companion-Robot-Based-on-Raspberry-Pi-and-ESP32/tree/74b095088fcc6f1871242446c238f18425b3e320)。

主固件保留了 [小智 ESP32 项目说明](firmware/robot/README.md) 和 [许可文件](firmware/robot/LICENSE)。提交本地改动前，请检查设备令牌、Wi-Fi 密码、人脸数据与运行数据库。
