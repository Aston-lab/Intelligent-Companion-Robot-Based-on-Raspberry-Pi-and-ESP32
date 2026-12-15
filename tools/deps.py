"""Install a module's locked dependencies or regenerate its lock with uv."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CLOUD = "raspberry_pi/cloud_server"
MODULES = {
    "platform": "raspberry_pi/platform_server",
    "cloud-cpu": CLOUD,
    "cloud-gpu": CLOUD,
    "pose": "fall_detection/pc_pose_server",
    "terminal": "pi_terminal",
    "csi": "csi",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("module", choices=MODULES)
    parser.add_argument("--lock", action="store_true", help="Update lock without installing")
    parser.add_argument("--python", default=sys.executable, help="Interpreter for a new environment")
    args = parser.parse_args()
    uv = shutil.which("uv")
    if not uv:
        sys.exit("Install uv with python -m pip install uv and add it to PATH.")

    module = args.module
    source = Path(MODULES[module])
    lock = source / f"{module}.lock"
    if args.lock:
        inputs = [source / "requirements.txt"]
        if source.as_posix() == CLOUD:
            runtime = module.split("-")[1]
            inputs.extend([source / f"requirements-{runtime}.txt",
                           source / "requirements-insightface.txt"])
        subprocess.run([
            uv, "pip", "compile", "--python", sys.executable, "--python-version", "3.11", "--universal",
            "--no-header", "--no-annotate", "--upgrade", "--output-file", lock, *inputs
        ], cwd=ROOT, check=True)
        return

    env = ROOT / ".venvs" / module
    python = env / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    if not python.is_file():
        subprocess.run([uv, "venv", "--python", args.python, env], cwd=ROOT, check=True)
    subprocess.run([uv, "pip", "install", "--python", python, "-r", lock],
                   cwd=ROOT, check=True)
    subprocess.run([uv, "pip", "check", "--python", python], cwd=ROOT, check=True)
    print(f"Python: {python}")


if __name__ == "__main__":
    main()
