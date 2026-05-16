#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Web 标定采图工具
================

通过浏览器预览摄像头并保存棋盘格标定图片，不依赖 X11/OpenCV 窗口。
"""

import socket
import threading
import time
from pathlib import Path

import cv2
from flask import Flask, Response, jsonify, request

from camera import VideoStream
from config import CameraConfig, CalibrationConfig


HOST = "0.0.0.0"
PORT = 5001
JPEG_QUALITY = 70
STREAM_INTERVAL = 0.03

app = Flask(__name__)

image_dir = Path(CalibrationConfig.IMAGE_DIR)
image_dir.mkdir(parents=True, exist_ok=True)

video = None
state_lock = threading.Lock()
save_count = 0
last_saved_path = ""
last_error = ""


def get_local_ip():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(("8.8.8.8", 80))
            return sock.getsockname()[0]
    except Exception:
        return "树莓派IP"


def build_image_path(count):
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    return image_dir / f"calib_{timestamp}_{count:03d}.jpg"


def next_image_path():
    global save_count
    image_path = build_image_path(save_count)
    while image_path.exists():
        save_count += 1
        image_path = build_image_path(save_count)
    return image_path


def read_frame():
    if video is None:
        return False, None
    return video.read()


def draw_preview_overlay(frame):
    preview = frame.copy()
    with state_lock:
        count = save_count
        saved = last_saved_path

    cv2.putText(
        preview,
        f"FPS: {video.get_fps():.1f}  Saved: {count}",
        (10, 34),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (0, 255, 0),
        2,
    )
    cv2.putText(
        preview,
        "Use browser button to save calibration image",
        (10, 68),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (0, 255, 255),
        2,
    )
    if saved:
        cv2.putText(
            preview,
            f"Last: {Path(saved).name}",
            (10, 102),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 255),
            2,
        )
    return preview


def generate_frames():
    while True:
        success, frame = read_frame()
        if not success or frame is None:
            time.sleep(0.01)
            continue

        preview = draw_preview_overlay(frame)
        ok, buffer = cv2.imencode(
            ".jpg",
            preview,
            [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY],
        )
        if not ok:
            time.sleep(STREAM_INTERVAL)
            continue

        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n\r\n" + buffer.tobytes() + b"\r\n"
        )
        time.sleep(STREAM_INTERVAL)


@app.route("/")
def index():
    return """
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Calibration Capture</title>
  <style>
    body { margin: 0; background: #111; color: #eee; font-family: Arial, sans-serif; text-align: center; }
    header { padding: 14px 10px 8px; }
    h2 { margin: 0 0 8px; font-size: 22px; }
    #stream { max-width: 100%; border: 2px solid #2ecc71; background: #000; }
    button { margin: 12px 6px; padding: 10px 22px; font-size: 17px; border: 0; border-radius: 4px; cursor: pointer; }
    #saveBtn { background: #2ecc71; color: #111; font-weight: bold; }
    #refreshBtn { background: #555; color: #fff; }
    #status { margin: 8px auto 14px; max-width: 960px; font-size: 15px; color: #ddd; word-break: break-all; }
  </style>
</head>
<body>
  <header>
    <h2>Calibration Capture</h2>
    <div>保存目录: <code>Calibrate_Images/</code></div>
  </header>
  <img id="stream" src="/video_feed" alt="camera stream">
  <div>
    <button id="saveBtn" onclick="saveImage()">保存当前帧</button>
    <button id="refreshBtn" onclick="refreshStatus()">刷新状态</button>
  </div>
  <div id="status">正在读取状态...</div>
  <script>
    async function refreshStatus() {
      const resp = await fetch('/status');
      const data = await resp.json();
      document.getElementById('status').innerText =
        '已保存: ' + data.save_count +
        ' | 最新: ' + (data.last_saved_path || '-') +
        (data.last_error ? ' | 错误: ' + data.last_error : '');
    }
    async function saveImage() {
      const btn = document.getElementById('saveBtn');
      btn.disabled = true;
      btn.innerText = '保存中...';
      try {
        const resp = await fetch('/save', { method: 'POST' });
        const data = await resp.json();
        document.getElementById('status').innerText =
          (data.success ? '保存成功: ' : '保存失败: ') +
          (data.path || data.error || '');
      } finally {
        btn.disabled = false;
        btn.innerText = '保存当前帧';
        refreshStatus();
      }
    }
    refreshStatus();
    setInterval(refreshStatus, 3000);
  </script>
</body>
</html>
"""


@app.route("/video_feed")
def video_feed():
    return Response(generate_frames(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/status")
def status():
    with state_lock:
        return jsonify(
            save_count=save_count,
            last_saved_path=last_saved_path,
            last_error=last_error,
        )


@app.route("/save", methods=["POST"])
def save_image():
    global save_count, last_saved_path, last_error

    success, frame = read_frame()
    if not success or frame is None:
        with state_lock:
            last_error = "当前没有可保存的摄像头画面"
        return jsonify(success=False, error=last_error), 503

    with state_lock:
        image_path = next_image_path()

    if not cv2.imwrite(str(image_path), frame):
        with state_lock:
            last_error = f"写入失败: {image_path}"
        print(f"[Capture] {last_error}")
        return jsonify(success=False, error=last_error), 500

    with state_lock:
        save_count += 1
        last_saved_path = str(image_path)
        last_error = ""

    print(f"[Capture] 已保存标定图片: {image_path}")
    return jsonify(success=True, path=str(image_path), save_count=save_count)


def main():
    global video

    video = VideoStream(
        camera_id=CameraConfig.CAMERA_ID,
        width=CameraConfig.WIDTH,
        height=CameraConfig.HEIGHT,
        fps=CameraConfig.FPS,
        buffer_size=CameraConfig.BUFFER_SIZE,
        fourcc=CameraConfig.FOURCC,
    )

    if not video.start():
        print("[Capture] 摄像头启动失败")
        return 1

    ip = get_local_ip()
    print(f"[Capture] Web采图服务已启动: http://{ip}:{PORT}")
    print(f"[Capture] 标定图片保存目录: {image_dir}")

    try:
        app.run(host=HOST, port=PORT, debug=False, use_reloader=False, threaded=True)
    except KeyboardInterrupt:
        print("[Capture] 用户中断")
    finally:
        video.stop()
        print("[Capture] 已退出")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
