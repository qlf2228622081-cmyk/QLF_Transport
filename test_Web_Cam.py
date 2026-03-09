# 2025年工创赛智能物流搬运赛道--西安理工大学塔吊结构--视觉部分开源(Web推流版)
# 时间：2025/8/14 版本号：1.0 + Web架构重构

import cv2
import numpy as np
import serial
import threading
import time
from flask import Flask, Response, request, jsonify

# ==========================================
# 1. 基础配置与全局变量
# ==========================================
# 串口变量
receive = [0, 0, 0, 0]
send = [0x66, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
unit = 0
unit_target = 1
fps_count = 0

# Web 推流共享画面与线程锁
shared_frame = None
frame_lock = threading.Lock()

# ==========================================
# 2. 卡尔曼滤波初始化 (保留原逻辑)
# ==========================================
kalman = cv2.KalmanFilter(2, 2)
kalman_2 = cv2.KalmanFilter(2, 2)
kalman_3 = cv2.KalmanFilter(2, 2)

kalman.measurementMatrix = np.array([[1, 0], [0, 1]], np.float32)
kalman_2.measurementMatrix = np.array([[1, 0], [0, 1]], np.float32)
kalman_3.measurementMatrix = np.array([[1, 0], [0, 1]], np.float32)

kalman.transitionMatrix = np.array([[1, 0], [0, 1]], np.float32)
kalman_2.transitionMatrix = np.array([[1, 0], [0, 1]], np.float32)
kalman_3.transitionMatrix = np.array([[1, 0], [0, 1]], np.float32)

kalman.processNoiseCov = np.array([[1, 0], [0, 1]], np.float32) * 1e-3
kalman_2.processNoiseCov = np.array([[1, 0], [0, 1]], np.float32) * 1e-3
kalman_3.processNoiseCov = np.array([[1, 0], [0, 1]], np.float32) * 1e-3

kalman.measurementNoiseCov = np.array([[1, 0], [0, 1]], np.float32) * 0.01
kalman_2.measurementNoiseCov = np.array([[1, 0], [0, 1]], np.float32) * 0.01
kalman_3.measurementNoiseCov = np.array([[1, 0], [0, 1]], np.float32) * 0.01

kalman.statePre = np.array([[6], [6]], np.float32)
kalman_2.statePre = np.array([[6], [6]], np.float32)
kalman_3.statePre = np.array([[6], [6]], np.float32)

last_measurement = current_measurement = np.array((2, 2), np.float32)
last_prediction = current_prediction = np.array((2, 2), np.float32)
last_measurement_2 = current_measurement_2 = np.array((2, 2), np.float32)
last_prediction_2 = current_prediction_2 = np.array((2, 2), np.float32)
last_measurement_3 = current_measurement_3 = np.array((2, 2), np.float32)
last_prediction_3 = current_prediction_3 = np.array((2, 2), np.float32)

def kalman_filter(measured_value):
    global kalman, last_measurement, current_measurement, last_prediction, current_prediction
    last_measurement = current_measurement
    last_prediction = current_prediction
    kalman.correct(measured_value)
    current_prediction = kalman.predict()
    return current_prediction

def kalman_filter_2(measured_value):
    global kalman_2, last_measurement_2, current_measurement_2, last_prediction_2, current_prediction_2
    last_measurement_2 = current_measurement_2
    last_prediction_2 = current_prediction_2
    kalman_2.correct(measured_value)
    current_prediction_2 = kalman_2.predict()
    return current_prediction_2

def kalman_filter_3(measured_value):
    global kalman_3, last_measurement_3, current_measurement_3, last_prediction_3, current_prediction_3
    last_measurement_3 = current_measurement_3
    last_prediction_3 = current_prediction_3
    kalman_3.correct(measured_value)
    current_prediction_3 = kalman_3.predict()
    return current_prediction_3

# ==========================================
# 3. 辅助函数与串口通信 (保留原逻辑)
# ==========================================
def u16_be(v):
    v = int(v) & 0xFFFF
    return (v >> 8) & 0xFF, v & 0xFF

def i16_be(v):
    v = int(v) & 0xFFFF
    return (v >> 8) & 0xFF, v & 0xFF

def build_packet(task, payload):
    packet = [0x66, int(task) & 0xFF]
    packet.extend(int(b) & 0xFF for b in payload)
    checksum = sum(packet[1:]) & 0xFF
    packet.append(checksum)
    packet.append(0x77)
    return bytearray(packet)

def uart_process():
    global receive, unit, unit_target
    while True:
        try:
            input_data = ser.read(4)
            com_input = list(input_data)
            if com_input:
                if len(com_input) != 4:
                    continue
                header, task, param, checksum = com_input[0], com_input[1], com_input[2], com_input[3]
                if header != 0x66:
                    continue
                calc = (task + param) & 0xFF
                if checksum != calc:
                    continue
                unit = task
                unit_target = param
        except Exception as e:
            pass

# 初始化串口设备 (注意确认你的树莓派串口号)
try:
    ser = serial.Serial(port="/dev/ttyAMA10", baudrate=115200, timeout=0.05)
    serial_thread = threading.Thread(target=uart_process)
    serial_thread.daemon = True
    serial_thread.start()
except Exception as e:
    print(f"串口初始化失败, 请检查 /dev/ttyAMA10 是否存在: {e}")

# ==========================================
# 4. 视觉处理函数 (保留原逻辑，删除 imshow)
# ==========================================
# 1. 专门负责“洗菜炒菜”的预处理函数
def preprocess_image(img):
    if img is None:
        return None
    gs_img = cv2.GaussianBlur(img, (5, 5), 0)
    hsv_img = cv2.cvtColor(gs_img, cv2.COLOR_BGR2HSV)
    erode_hsv = cv2.erode(hsv_img, None, iterations=2)
    return erode_hsv

# 2. 专门负责“挑豆子”的颜色寻找函数（注意它的第一个参数变成了 erode_hsv）
def find_color_center(erode_hsv, color, size_code):
    color_dist = {
        'red': {'Lower1': np.array([156, 60, 60]), 'Upper1': np.array([180, 255, 255]),
                'Lower2': np.array([0, 60, 60]), 'Upper2': np.array([6, 255, 255])},
        'blue': {'Lower': np.array([100, 100, 45]), 'Upper': np.array([124, 255, 255])},
        'green': {'Lower': np.array([38, 80, 45]), 'Upper': np.array([90, 255, 255])}
    }
    
    if erode_hsv is None:
        return None, None
        
    if color == 'red':
        mask1 = cv2.inRange(erode_hsv, color_dist[color]['Lower1'], color_dist[color]['Upper1'])
        mask2 = cv2.inRange(erode_hsv, color_dist[color]['Lower2'], color_dist[color]['Upper2'])
        mask = mask1 + mask2
    else:
        mask = cv2.inRange(erode_hsv, color_dist[color]['Lower'], color_dist[color]['Upper'])
        
    cnts = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    if len(cnts) > 0:
        c = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(c) > size_code:
            rect = cv2.minAreaRect(c)
            return int(rect[0][0]), int(rect[0][1])
    return None, None
    
def color_circle_position(img):
    erode_hsv = cv2.erode(img, None, iterations=2)
    kernel = np.ones((7, 7), np.uint8)
    diRange_hsv = cv2.dilate(erode_hsv, kernel, 1)
    gray_img = cv2.cvtColor(diRange_hsv, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(clipLimit=5.0, tileGridSize=(8, 8))
    clahed = clahe.apply(gray_img)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    gradient = cv2.morphologyEx(gray_img, cv2.MORPH_GRADIENT, kernel)
    result = cv2.GaussianBlur(gradient, (7, 7), 3, 3)
    eqal_img = cv2.convertScaleAbs(result, alpha=4, beta=0)
    
    # 移除了 imshow
    
    eqal_img = cv2.GaussianBlur(eqal_img, (7, 7), 3, 3)
    retval, threshold_img = cv2.threshold(eqal_img, 70, 255, cv2.THRESH_BINARY)
    threshold_img = cv2.GaussianBlur(threshold_img, (9, 9), 3, 3)
    circles = cv2.HoughCircles(threshold_img, cv2.HOUGH_GRADIENT_ALT, 1.5, 50, param1=100, param2=0.95, minRadius=15, maxRadius=50)

    try:
        if len(circles[0]) == 3:
            circles = np.uint16(np.around(circles))
            for circle in circles[0, :]:
                cv2.circle(img, (circle[0], circle[1]), circle[2], (0, 0, 255), 2)
                cv2.circle(img, (circle[0], circle[1]), 2, (255, 0, 0), 2)
            circle_all = [circles[0][0], circles[0][1], circles[0][2]]
            circle_list = sorted(circle_all, key=lambda x: x[0])
            return (circle_list[0][0], circle_list[0][1], circle_list[1][0], circle_list[1][1], circle_list[2][0], circle_list[2][1])
    except:
        pass
    return None

def Judgeposition(qx1, qx2, qx3):
    return sorted([0, 1, 2], key=lambda i: [qx1, qx2, qx3][i])

def Judgeorder(qx1, qx2, qx3):
    sorted_indices = Judgeposition(qx1, qx2, qx3)
    if sorted_indices == [2, 1, 0]: return 0x01
    elif sorted_indices == [2, 0, 1]: return 0x02
    elif sorted_indices == [1, 2, 0]: return 0x03
    elif sorted_indices == [1, 0, 2]: return 0x04
    elif sorted_indices == [0, 2, 1]: return 0x05
    elif sorted_indices == [0, 1, 2]: return 0x06

# ==========================================
# 5. Flask Web 推流服务
# ==========================================
app = Flask(__name__)

@app.route('/')
def index():
    return '''
    <html>
        <head>
            <title>Transport Vision</title>
            <style>
                body { background-color:black; text-align:center; color:white; }
                button {
                    margin:5px; padding:8px 16px; font-size:16px;
                    border-radius:4px; border:none; cursor:pointer;
                }
                .idle { background:#555; }
                .mode1 { background:#1e90ff; }
                .mode2 { background:#32cd32; }
                .mode3 { background:#ffa500; }
                .mode4 { background:#8a2be2; }
                .mode5 { background:#ff1493; }
                .mode8 { background:#ff4500; }
            </style>
            <script>
                function setMode(unit, target) {
                    fetch('/set_mode', {
                        method: 'POST',
                        headers: { 'Content-Type': 'application/json' },
                        body: JSON.stringify({ unit: unit, target: target })
                    }).then(r => r.json()).then(d => {
                        document.getElementById('status').innerText =
                            '当前模式 unit=' + d.unit + ' , target=' + d.unit_target;
                    }).catch(err => console.log(err));
                }
            </script>
        </head>
        <body>
            <h2>Transport Vision< - Active</h2>
            <div id="status" style="margin-bottom:10px;">
                当前模式 unit=0 , target=0
            </div>

            <div style="margin-bottom:10px;">
                <button class="idle" onclick="setMode(0,0)">空闲 (unit=0)</button>
                <button class="mode1" onclick="setMode(1,0)">模式1: 三色平均 (unit=1)</button>
                <button class="mode2" onclick="setMode(2,1)">模式2: 单色识别-红 (2,1)</button>
                <button class="mode2" onclick="setMode(2,2)">模式2: 单色识别-绿 (2,2)</button>
                <button class="mode2" onclick="setMode(2,3)">模式2: 单色识别-蓝 (2,3)</button>
                <button class="mode3" onclick="setMode(3,0)">模式3: 三环定位 (unit=3)</button>
                <button class="mode4" onclick="setMode(4,0)">模式4: 另一三环 (unit=4)</button>
                <button class="mode5" onclick="setMode(5,0)">模式5: 三环平均 (unit=5)</button>
                <button class="mode8" onclick="setMode(8,0)">模式8: 排列+倾角 (unit=8)</button>
            </div>

            <img src="/video_feed" style="max-width:100%; border:2px solid green;">
        </body>
    </html>
    '''

@app.route('/set_mode', methods=['POST'])
def set_mode():
    global unit, unit_target
    data = request.get_json(silent=True) or {}
    try:
        unit = int(data.get('unit', 0))
        unit_target = int(data.get('target', 0))
    except Exception:
        unit = 0
        unit_target = 0
    return jsonify(success=True, unit=unit, unit_target=unit_target)

def generate_frames():
    global shared_frame
    while True:
        encode_frame = None
        with frame_lock:
            if shared_frame is not None:
                encode_frame = shared_frame.copy()

        if encode_frame is None:
            time.sleep(0.01)
            continue

        ret, buffer = cv2.imencode(
    '.jpg',
    encode_frame,
    [int(cv2.IMWRITE_JPEG_QUALITY), 60]  # 质量 0~100，60 基本够用
)
        if not ret:
            continue
        frame_bytes = buffer.tobytes()
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
        # 【关键修复】：强制推流线程每次发完图睡 30ms，限制推流最大帧率在 33fps 左右，防止榨干 CPU！
        time.sleep(0.03)

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

def start_web_server():
    # 关闭 debug 和 reloader 防止在子线程中报错
    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)

# ==========================================
# 6. 核心视觉主循环
# ==========================================
if __name__ == "__main__":
    # 开启 Flask 推流线程
    web_thread = threading.Thread(target=start_web_server)
    web_thread.daemon = True
    web_thread.start()
    print(">>> Web推流服务已启动，请访问 http://树莓派IP:5000")

    # 强制 V4L2 驱动，开启 MJPG 格式，设置无延迟缓冲
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2) 
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 60)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1) # 【关键】干掉积压延迟
    
    loop_counter = 0
    prev_time = time.time()
    fps_smooth = 0
    
    while True:
        success, img0 = cap.read()
        if not success:
            continue
            
        loop_counter += 1
        
        # 计算并绘制实时 FPS（仅绘制在推流画面上，不影响算法）
        curr_time = time.time()
        dt = curr_time - prev_time
        prev_time = curr_time
        if dt > 0:
            current_fps = 1.0 / dt
            fps_smooth = 0.9 * fps_smooth + 0.1 * current_fps
        cv2.putText(img0, f"FPS: {int(fps_smooth)} Unit: {unit}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

        # 【核心新增】：如果是需要识别颜色的模式，全图只做一次预处理！
        erode_hsv = None
        if unit in [1, 2, 4, 8]:
            erode_hsv = preprocess_image(img0)

        # ---------------- 原版业务逻辑开始 ----------------
        if unit == 0:
            if loop_counter % 40 == 0:
                print(f">>> [系统正常] 当前空闲 (Unit=0) | 等待电控指令...")
        else:
            if loop_counter % 20 == 0:
                print(f"【当前状态 {unit}】 指令参数 unit_target={unit_target}")

        if unit == 1:
            # 防止刷屏，限制一下基础的打印频率
            if loop_counter % 30 == 0:
                print(">>> 正在识别物料盘，需要同时找到红绿蓝 (Unit=1)...")
            try:
                # 传入已经处理好的 erode_hsv
                poz_x1, poz_y1 = find_color_center(erode_hsv, 'red', 2000)
                poz_x2, poz_y2 = find_color_center(erode_hsv, 'green', 2000)
                poz_x3, poz_y3 = find_color_center(erode_hsv, 'blue', 2000)

                # ===Debug 画出三个物料的独立识别点===
                if poz_x1 is not None: cv2.circle(img0, (poz_x1, poz_y1), 10, (0, 0, 255), -1) # 标红点 (OpenCV是BGR)
                if poz_x2 is not None: cv2.circle(img0, (poz_x2, poz_y2), 10, (0, 255, 0), -1) # 标绿点
                if poz_x3 is not None: cv2.circle(img0, (poz_x3, poz_y3), 10, (255, 0, 0), -1) # 标蓝点

                # 确保三个点都找到了再计算中心
                if poz_x1 is not None and poz_x2 is not None and poz_x3 is not None:
                    poz_x0 = int((poz_x1 + poz_x2 + poz_x3) / 3)
                    poz_y0 = int((poz_y1 + poz_y2 + poz_y3) / 3)
                    
                    # 1. 绘制原始视觉裸坐标（黄色大空心圈），用于观察原始抖动
                    cv2.circle(img0, (poz_x0, poz_y0), 15, (0, 255, 255), 2)

                    # 卡尔曼滤波计算出平滑后的中心点坐标
                    z = np.array([[poz_x0], [poz_y0]], dtype=np.float32)
                    x = kalman_filter(z)
                    qx0, qy0 = int(x[0][0]), int(x[1][0])
                    
                    # 2. 绘制滤波后的下发坐标（红色实心点），并标注文字
                    cv2.circle(img0, (qx0, qy0), 5, (0, 0, 255), -1)
                    cv2.putText(img0, f"Target: ({qx0},{qy0})", (qx0 + 15, qy0), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

                    # 打包发送给主控板
                    xH, xL = u16_be(qx0)
                    yH, yL = u16_be(qy0)
                    FH = build_packet(0x01, [xH, xL, yH, yL])
                    
                    try: 
                        ser.write(FH) 
                        # 限制成功日志的打印频率，防止刷屏（一秒打印两次左右）
                        if loop_counter % 15 == 0:
                            # 将发送的十六进制数据包打印出来，方便和下位机核对
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            print(f"✅ [物料盘识别] 滤波后坐标:({qx0}, {qy0}) | 已发串口: [{hex_str}]")
                    except Exception as e: 
                        print(f"❌ 串口发送失败: {e}")
            except Exception as e:
                pass

        elif unit == 2:
            color_name = {1: "红色", 2: "绿色", 3: "蓝色"}.get(unit_target, "未知")
            
            # 限制提示打印频率
            if loop_counter % 30 == 0:
                print(f">>> 正在搜索 {color_name} 物料 (Unit=2)...")
                
            try:
                poz_x0, poz_y0 = None, None
                if unit_target == 1:
                    poz_x0, poz_y0 = find_color_center(erode_hsv, 'red', 4000)
                    send[2] = 0x01
                elif unit_target == 2:
                    poz_x0, poz_y0 = find_color_center(erode_hsv, 'green', 4000)
                    send[2] = 0x02
                elif unit_target == 3:
                    poz_x0, poz_y0 = find_color_center(erode_hsv, 'blue', 4000)
                    send[2] = 0x03
                
                if poz_x0 is not None and poz_y0 is not None:
                    # 1. 绘制原始视觉裸坐标（黄色大空心圈）
                    cv2.circle(img0, (poz_x0, poz_y0), 15, (0, 255, 255), 2)
                    
                    z = np.array([[poz_x0], [poz_y0]], dtype=np.float32)
                    x = kalman_filter(z)
                    qx0, qy0 = int(x[0][0]), int(x[1][0])
                    
                    # 2. 绘制滤波后的平滑坐标（红色实心点）及文字
                    cv2.circle(img0, (qx0, qy0), 5, (0, 0, 255), -1)
                    cv2.putText(img0, f"Target: ({qx0},{qy0})", (qx0 + 15, qy0), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

                    color = int(send[2]) & 0xFF
                    xH, xL = u16_be(qx0)
                    yH, yL = u16_be(qy0)
                    FH = build_packet(0x02, [color, xH, xL, yH, yL])
                    
                    try: 
                        ser.write(FH) 
                        # 限制成功日志频率
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            print(f"✅ [单色识别] {color_name}中心:({qx0}, {qy0}) | 已发串口: [{hex_str}]")
                    except Exception as e: 
                        print(f"❌ 串口发送失败: {e}")
            except:
                pass

        elif unit == 3:
            # 备注：Unit 3 是色环识别（未使用 find_color_center），我们先保持原样，只加个限流打印
            if loop_counter % 30 == 0:
                print(">>> 正在进行色环定位 (Unit=3)...")
            try:
                result = color_circle_position(img0)
                if result:
                    poz_x1, poz_y1, poz_x2, poz_y2, poz_x3, poz_y3 = result
                    z1 = np.array([[poz_x1], [poz_y1]], dtype=np.float32)
                    x1 = kalman_filter(z1)
                    qy1 = int(x1[1][0])

                    z2 = np.array([[poz_x2], [poz_y2]], dtype=np.float32)
                    x2 = kalman_filter_2(z2)
                    qx2, qy2 = int(x2[0][0]), int(x2[1][0])

                    z3 = np.array([[poz_x3], [poz_y3]], dtype=np.float32)
                    x3 = kalman_filter_3(z3)
                    qy3 = int(x3[1][0])

                    y_diff = qy1 - qy3
                    
                    # 简单可视化
                    cv2.putText(img0, f"Diff(L-R): {y_diff}", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                    
                    xH, xL = u16_be(qx2)
                    yH, yL = u16_be(qy2)
                    zH, zL = i16_be(y_diff)
                    FH = build_packet(0x03, [xH, xL, yH, yL, zH, zL])
                    
                    try: 
                        ser.write(FH) 
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            print(f"✅ [色环定位] 中心:({qx2}, {qy2}) | 倾斜:{y_diff} | 已发串口: [{hex_str}]")
                    except Exception as e: 
                        print(f"❌ 串口发送失败: {e}")
            except:
                pass

        elif unit == 4:
            if loop_counter % 30 == 0:
                print(">>> 正在进行码垛定位，寻找蓝绿红物料 (Unit=4)...")
            try:
                poz_x1, poz_y1 = find_color_center(erode_hsv, 'blue', 3000)
                poz_x2, poz_y2 = find_color_center(erode_hsv, 'green', 3000)
                poz_x3, poz_y3 = find_color_center(erode_hsv, 'red', 3000)
                
                # 绘制三个物料的原始裸坐标（黄色圈）
                if poz_x1: cv2.circle(img0, (poz_x1, poz_y1), 10, (0, 255, 255), 2)
                if poz_x2: cv2.circle(img0, (poz_x2, poz_y2), 10, (0, 255, 255), 2)
                if poz_x3: cv2.circle(img0, (poz_x3, poz_y3), 10, (0, 255, 255), 2)

                if poz_x1 and poz_x2 and poz_x3:
                    z1 = np.array([[poz_x1], [poz_y1]], dtype=np.float32)
                    x1 = kalman_filter(z1)
                    qx1, qy1 = int(x1[0][0]), int(x1[1][0]) # 注意：原代码此处为qy1，稍作修正提取

                    z2 = np.array([[poz_x2], [poz_y2]], dtype=np.float32)
                    x2 = kalman_filter_2(z2)
                    qx2, qy2 = int(x2[0][0]), int(x2[1][0])

                    z3 = np.array([[poz_x3], [poz_y3]], dtype=np.float32)
                    x3 = kalman_filter_3(z3)
                    qx3, qy3 = int(x3[0][0]), int(x3[1][0])
                    
                    y_diff = qy1 - qy3
                    
                    # 用各自颜色的实心点代表滤波后的坐标
                    cv2.circle(img0, (qx1, qy1), 5, (255, 0, 0), -1) # 蓝点
                    cv2.circle(img0, (qx2, qy2), 5, (0, 255, 0), -1) # 绿点
                    cv2.circle(img0, (qx3, qy3), 5, (0, 0, 255), -1) # 红点
                    
                    # 画一条白色的辅助线连接蓝红，直观展示倾斜状态
                    cv2.line(img0, (qx1, qy1), (qx3, qy3), (255, 255, 255), 2)
                    
                    cv2.putText(img0, f"Diff(B-R): {y_diff}", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                    cv2.putText(img0, f"Target(G): ({qx2},{qy2})", (qx2 + 15, qy2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                    xH, xL = u16_be(qx2)
                    yH, yL = u16_be(qy2)
                    zH, zL = i16_be(y_diff)
                    FH = build_packet(0x04, [xH, xL, yH, yL, zH, zL])
                    
                    try: 
                        ser.write(FH) 
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            print(f"✅ [码垛定位] 基准(绿):({qx2}, {qy2}) | 倾斜差:{y_diff} | 已发串口: [{hex_str}]")
                    except Exception as e: 
                        print(f"❌ 串口发送失败: {e}")
            except:
                pass

        elif unit == 5:
            if loop_counter % 30 == 0:
                print(">>> 正在进行决赛物料盘定位 (Unit=5)...")
            try:
                result = color_circle_position(img0)
                if result:
                    poz_x1, poz_y1, poz_x2, poz_y2, poz_x3, poz_y3 = result
                    poz_x0 = int((poz_x1 + poz_x2 + poz_x3) / 3)
                    poz_y0 = int((poz_y1 + poz_y2 + poz_y3) / 3)
                    
                    cv2.circle(img0, (poz_x0, poz_y0), 15, (0, 255, 255), 2)
                    
                    z = np.array([[poz_x0], [poz_y0]], dtype=np.float32)
                    x = kalman_filter(z)
                    qx0, qy0 = int(x[0][0]), int(x[1][0])
                    
                    cv2.circle(img0, (qx0, qy0), 5, (0, 0, 255), -1)
                    
                    xH, xL = u16_be(qx0)
                    yH, yL = u16_be(qy0)
                    FH = build_packet(0x05, [xH, xL, yH, yL])
                    try: 
                        ser.write(FH) 
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            print(f"✅ [物料盘] 中心:({qx0}, {qy0}) | 已发串口: [{hex_str}]")
                    except Exception as e: 
                        print(f"❌ 串口发送失败: {e}")
            except:
                pass

        elif unit == 8:
            if loop_counter % 30 == 0:
                print(">>> 正在进行抓取校准与排序，寻找蓝绿红物料 (Unit=8)...")
            try:
                poz_x1, poz_y1 = find_color_center(erode_hsv, 'blue',2000)
                poz_x2, poz_y2 = find_color_center(erode_hsv, 'green',2000)
                poz_x3, poz_y3 = find_color_center(erode_hsv, 'red',2000)
                
                # 绘制三个物料的原始裸坐标
                if poz_x1: cv2.circle(img0, (poz_x1, poz_y1), 10, (0, 255, 255), 2)
                if poz_x2: cv2.circle(img0, (poz_x2, poz_y2), 10, (0, 255, 255), 2)
                if poz_x3: cv2.circle(img0, (poz_x3, poz_y3), 10, (0, 255, 255), 2)

                if poz_x1 and poz_x2 and poz_x3:
                    x1 = kalman_filter(np.array([[poz_x1], [poz_y1]], dtype=np.float32))
                    qx1, qy1 = int(x1[0][0]), int(x1[1][0])

                    x2 = kalman_filter_2(np.array([[poz_x2], [poz_y2]], dtype=np.float32))
                    qx2, qy2 = int(x2[0][0]), int(x2[1][0])

                    x3 = kalman_filter_3(np.array([[poz_x3], [poz_y3]], dtype=np.float32))
                    qx3, qy3 = int(x3[0][0]), int(x3[1][0])

                    sorted_indices = Judgeposition(qx1, qx2, qx3)
                    order = Judgeorder(qx1, qx2, qx3)

                    middle_y = [qy1, qy2, qy3][sorted_indices[1]]
                    middle_x = [qx1, qx2, qx3][sorted_indices[1]]
                    
                    left_x = [qx1, qx2, qx3][sorted_indices[0]]
                    left_y = [qy1, qy2, qy3][sorted_indices[0]]
                    
                    right_x = [qx1, qx2, qx3][sorted_indices[2]]
                    right_y = [qy1, qy2, qy3][sorted_indices[2]]
                    
                    y_diff = left_y - right_y

                    # 画各颜色的滤波点
                    cv2.circle(img0, (qx1, qy1), 5, (255, 0, 0), -1) # 蓝
                    cv2.circle(img0, (qx2, qy2), 5, (0, 255, 0), -1) # 绿
                    cv2.circle(img0, (qx3, qy3), 5, (0, 0, 255), -1) # 红
                    
                    # 连线：从最左边物料连到最右边物料，用于直观看倾斜度
                    cv2.line(img0, (left_x, left_y), (right_x, right_y), (255, 255, 255), 2)
                    
                    # 用大准星圈出中间要抓取的物料
                    cv2.circle(img0, (middle_x, middle_y), 15, (0, 0, 255), 3)
                    
                    # 将顺序码翻译成人类可读的颜色排列
                    order_map = {1: "RGB", 2: "RBG", 3: "GRB", 4: "GBR", 5: "BRG", 6: "BGR"}
                    order_str = order_map.get(order, "Unknown")
                    
                    # 在屏幕左上角打出关键信息
                    cv2.putText(img0, f"Order: {order_str} (0x{order:02X})", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)
                    cv2.putText(img0, f"Diff(L-R): {y_diff}", (10, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                    cv2.putText(img0, f"Target: ({middle_x},{middle_y})", (middle_x + 20, middle_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

                    xH, xL = u16_be(middle_x)
                    yH, yL = u16_be(middle_y)
                    zH, zL = i16_be(y_diff)
                    order_val = int(order) & 0xFF
                    FH = build_packet(0x08, [xH, xL, yH, yL, zH, zL, order_val])
                    
                    try: 
                        ser.write(FH) 
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            print(f"✅ [抓取校准] 顺序:{order_str} | 中心:({middle_x}, {middle_y}) | 倾斜:{y_diff} | 已发串口: [{hex_str}]")
                    except Exception as e: 
                        print(f"❌ 串口发送失败: {e}")
            except:
                pass

        # ---------------- 你的原版业务逻辑结束 ----------------

        # 【核心交接点】：将处理完的画面安全交给 Web 推流线程
        with frame_lock:
            shared_frame = img0.copy()