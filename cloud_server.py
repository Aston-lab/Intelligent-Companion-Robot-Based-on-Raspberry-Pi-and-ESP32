# cloud_server.py — ESP32 CSI 模板云端存储服务器
from flask import Flask, request, jsonify
import os

app = Flask(__name__)
DATA_DIR = "templates"
os.makedirs(DATA_DIR, exist_ok=True)

@app.route('/api/templates/upload', methods=['POST'])
def upload():
    device_id = request.headers.get('X-ASDUN-Device-Id', 'unknown')
    data = request.get_data()
    path = os.path.join(DATA_DIR, f"{device_id}.bin")
    with open(path, 'wb') as f:
        f.write(data)
    samples = (len(data) - 8) // 1921
    print(f"[UPLOAD] {device_id}: {samples} samples saved")
    return jsonify({"status": "ok", "samples": samples})

@app.route('/api/templates/<device_id>', methods=['GET'])
def download(device_id):
    path = os.path.join(DATA_DIR, f"{device_id}.bin")
    if not os.path.exists(path):
        return "not found", 404
    with open(path, 'rb') as f:
        data = f.read()
    print(f"[DOWNLOAD] {device_id}: {len(data)} bytes")
    return data, 200, {'Content-Type': 'application/octet-stream'}

@app.route('/api/status', methods=['POST'])
def status():
    print(f"[STATUS] {request.json}")
    return jsonify({"status": "ok"})

if __name__ == '__main__':
    app.run(host='0.0.0.0', port=9000)
