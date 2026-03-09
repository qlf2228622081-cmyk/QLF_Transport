import cv2
import time
from flask import Flask, Response

app = Flask(__name__)

# 初始化摄像头
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 60)

# 【核心优化】：将底层缓冲区设为 1，消除 OpenCV 积压导致的延迟
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

def generate_frames():
    prev_time = time.time()
    fps_smooth = 0 # 用于平滑显示的 FPS 变量
    
    while True:
        success, frame = cap.read()
        if not success:
            break
            
        # 1. 计算处理这帧画面的真实 FPS
        curr_time = time.time()
        dt = curr_time - prev_time
        prev_time = curr_time
        
        # 简单的指数滑动平均，防止 FPS 数字闪烁太快看不清
        if dt > 0:
            current_fps = 1.0 / dt
            fps_smooth = 0.9 * fps_smooth + 0.1 * current_fps
            
        # 2. 将 FPS 实时画在画面上
        cv2.putText(frame, f"Real FPS: {int(fps_smooth)}", (10, 40), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(frame, "Low Latency Mode", (10, 80), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 165, 255), 2)

        # 压缩推流
        ret, buffer = cv2.imencode('.jpg', frame)
        frame_bytes = buffer.tobytes()
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')

# 解决 404 问题：添加根目录路由，直接返回一个内嵌视频流的网页
@app.route('/')
def index():
    return '''
    <html>
        <head><title>Camera Test</title></head>
        <body style="background-color:black; text-align:center;">
            <h2 style="color:white;">Vision Debug Stream</h2>
            <img src="/video_feed" style="max-width:100%; border:2px solid green;">
        </body>
    </html>
    '''

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

if __name__ == "__main__":
    print(">>> 启动成功！现在可以直接在浏览器输入: http://10.203.41.221:5000")
    app.run(host='0.0.0.0', port=5000, threaded=True)
