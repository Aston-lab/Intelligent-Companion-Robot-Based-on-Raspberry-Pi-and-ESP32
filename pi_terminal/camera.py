from flask import Flask, Response, jsonify
import cv2
import time
import threading

app = Flask(__name__)

CAMERA_INDEX = 0
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
JPEG_QUALITY = 80

camera = None
camera_lock = threading.Lock()


def open_camera():
    global camera

    with camera_lock:
        if camera is not None and camera.isOpened():
            return camera

        print(f"Opening USB camera /dev/video{CAMERA_INDEX}", flush=True)
        camera = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_V4L2)
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))

        if not camera.isOpened():
            camera.release()
            camera = None
            raise RuntimeError(f"Could not open USB camera /dev/video{CAMERA_INDEX}")

        return camera


def generate_frames():
    while True:
        try:
            cam = open_camera()

            with camera_lock:
                ok, frame = cam.read()

            if not ok:
                print("Failed to read frame from USB camera", flush=True)
                time.sleep(0.2)
                continue

            ok, buffer = cv2.imencode(
                ".jpg",
                frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
            )

            if not ok:
                print("Failed to encode frame", flush=True)
                time.sleep(0.2)
                continue

            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n\r\n" +
                buffer.tobytes() +
                b"\r\n"
            )
        except GeneratorExit:
            break
        except Exception as error:
            print("Camera stream error:", error, flush=True)
            time.sleep(1)


@app.route("/health", methods=["GET"])
def health():
    return jsonify({
        "ok": True,
        "message": "USB camera stream server is running",
        "camera_index": CAMERA_INDEX,
        "video_url": "/video_feed"
    })


@app.route("/video_feed", methods=["GET"])
def video_feed():
    return Response(
        generate_frames(),
        mimetype="multipart/x-mixed-replace; boundary=frame"
    )


@app.route("/shutdown", methods=["POST"])
def shutdown():
    global camera

    with camera_lock:
        if camera is not None:
            camera.release()
            camera = None

    return jsonify({
        "ok": True,
        "message": "USB camera released"
    })


if __name__ == "__main__":
    print("USB camera stream server starting", flush=True)
    print("Open this in browser: http://树莓派IP:8000/video_feed", flush=True)
    app.run(host="0.0.0.0", port=8000, threaded=True)
