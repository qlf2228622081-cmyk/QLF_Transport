# 2025年工创赛智能物流搬运赛道--西安理工大学塔吊结构--视觉部分开源(Web推流版)
# 时间：2025/8/14 版本号：1.0 + Web架构重构

import cv2
import numpy as np
import serial
import threading
import time
import json
from pathlib import Path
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

# 可在线调参的全局参数字典（Web面板可实时修改，下一帧立即生效）
params = {
    # ---- HoughCircles 圆环检测 (影响 unit=3 色环粗定位, unit=5 色环中心平均, unit=6 细校准) ----
    'hc_param1': 100,        # Canny边缘检测高阈值：越大越不敏感，画面噪点多→提高
    'hc_param2': 0.95,       # 圆心累积阈值(最关键)：0.9~1.0，圆弧越不完整越要降低；蓝弧误检→提高
    'hc_minRadius': 15,      # 最小圆半径(px)：过滤画面噪点的小圆
    'hc_maxRadius': 70,      # 最大圆半径(px)：摄像头下降后环变大→必须增大此值(建议80~150)
    'hc_minDist': 50,        # 两圆心最小间距(px)：防止一个残缺弧被拆成两个圆

    # ---- 红色 HSV 阈值(两段) (影响 unit=1/2/4/8 中红色识别) ----
    'red1_H_low': 156, 'red1_H_high': 180,
    'red1_S_low': 60,  'red1_S_high': 255,
    'red1_V_low': 60,  'red1_V_high': 255,
    'red2_H_low': 0,   'red2_H_high': 6,
    'red2_S_low': 60,  'red2_S_high': 255,
    'red2_V_low': 60,  'red2_V_high': 255,

    # ---- 蓝色 HSV 阈值 (影响 unit=1/2/4/8 中蓝色识别) ----
    'blue_H_low': 100, 'blue_H_high': 124,
    'blue_S_low': 100, 'blue_S_high': 255,
    'blue_V_low': 45,  'blue_V_high': 255,

    # ---- 绿色 HSV 阈值 (影响 unit=1/2/4/8 中绿色识别) ----
    'green_H_low': 38,  'green_H_high': 90,
    'green_S_low': 80,  'green_S_high': 255,
    'green_V_low': 45,  'green_V_high': 255,

    # ---- 各模式最小面积阈值 ----
    'size_1': 2000,          # unit=1 物料盘三色平均
    'size_2': 4000,          # unit=2 单色识别
    'size_4': 3000,          # unit=4 码垛定位(绿基准)
    'size_8': 2000,          # unit=8 码垛抓取校准+排序
}

# 粗校准中间环坐标（供 unit=6 色环细校准做空间约束）
coarse_cx = None
coarse_cy = None

# 用户调参持久化文件
PARAMS_FILE = Path("user_params.json")


def save_params():
    """将当前 params 保存到 JSON 文件"""
    try:
        with open(PARAMS_FILE, "w", encoding="utf-8") as f:
            json.dump(params, f, indent=2)
    except Exception as e:
        print(f"[Params] 保存失败: {e}")


def load_params():
    """启动时从 JSON 文件加载参数，覆盖默认值"""
    if PARAMS_FILE.exists():
        try:
            with open(PARAMS_FILE, "r", encoding="utf-8") as f:
                saved = json.load(f)
            for k in saved:
                if k in params:
                    params[k] = saved[k]
            print(f"[Params] 已载入用户保存参数 ({PARAMS_FILE})")
        except Exception as e:
            print(f"[Params] 载入失败: {e}")
    else:
        print(f"[Params] 未找到用户参数文件，使用默认值")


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
def preprocess_image(img):
    if img is None:
        return None
    gs_img = cv2.GaussianBlur(img, (5, 5), 0)
    hsv_img = cv2.cvtColor(gs_img, cv2.COLOR_BGR2HSV)
    erode_hsv = cv2.erode(hsv_img, None, iterations=2)
    return erode_hsv

def find_color_center(erode_hsv, color, size_code):
    if erode_hsv is None:
        return None, None
        
    if color == 'red':
        mask1 = cv2.inRange(erode_hsv,
            np.array([params['red1_H_low'], params['red1_S_low'], params['red1_V_low']], dtype=np.uint8),
            np.array([params['red1_H_high'], params['red1_S_high'], params['red1_V_high']], dtype=np.uint8))
        mask2 = cv2.inRange(erode_hsv,
            np.array([params['red2_H_low'], params['red2_S_low'], params['red2_V_low']], dtype=np.uint8),
            np.array([params['red2_H_high'], params['red2_S_high'], params['red2_V_high']], dtype=np.uint8))
        mask = mask1 + mask2
    elif color == 'blue':
        mask = cv2.inRange(erode_hsv,
            np.array([params['blue_H_low'], params['blue_S_low'], params['blue_V_low']], dtype=np.uint8),
            np.array([params['blue_H_high'], params['blue_S_high'], params['blue_V_high']], dtype=np.uint8))
    else:
        mask = cv2.inRange(erode_hsv,
            np.array([params['green_H_low'], params['green_S_low'], params['green_V_low']], dtype=np.uint8),
            np.array([params['green_H_high'], params['green_S_high'], params['green_V_high']], dtype=np.uint8))
        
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
    eqal_img = cv2.GaussianBlur(eqal_img, (7, 7), 3, 3)
    retval, threshold_img = cv2.threshold(eqal_img, 70, 255, cv2.THRESH_BINARY)
    threshold_img = cv2.GaussianBlur(threshold_img, (9, 9), 3, 3)
    circles = cv2.HoughCircles(threshold_img, cv2.HOUGH_GRADIENT_ALT, 1.5, params['hc_minDist'], param1=params['hc_param1'], param2=params['hc_param2'], minRadius=params['hc_minRadius'], maxRadius=params['hc_maxRadius'])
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

def find_best_circle(img):
    if img is None:
        return None, None
    erode_hsv = cv2.erode(img, None, iterations=2)
    kernel = np.ones((7, 7), np.uint8)
    diRange_hsv = cv2.dilate(erode_hsv, kernel, 1)
    gray_img = cv2.cvtColor(diRange_hsv, cv2.COLOR_BGR2GRAY)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    gradient = cv2.morphologyEx(gray_img, cv2.MORPH_GRADIENT, kernel)
    result = cv2.GaussianBlur(gradient, (7, 7), 3, 3)
    eqal_img = cv2.convertScaleAbs(result, alpha=4, beta=0)
    eqal_img = cv2.GaussianBlur(eqal_img, (7, 7), 3, 3)
    retval, threshold_img = cv2.threshold(eqal_img, 70, 255, cv2.THRESH_BINARY)
    threshold_img = cv2.GaussianBlur(threshold_img, (9, 9), 3, 3)
    circles = cv2.HoughCircles(threshold_img, cv2.HOUGH_GRADIENT_ALT, 1.5,
                                params['hc_minDist'],
                                param1=params['hc_param1'],
                                param2=params['hc_param2'],
                                minRadius=params['hc_minRadius'],
                                maxRadius=params['hc_maxRadius'])
    if circles is not None and len(circles[0]) > 0:
        best = circles[0][0]
        cx, cy, r = int(best[0]), int(best[1]), int(best[2])
        cv2.circle(img, (cx, cy), r, (0, 0, 255), 2)
        cv2.circle(img, (cx, cy), 2, (255, 0, 0), 2)
        return cx, cy
    return None, None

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
                .mode6 { background:#00bcd4; }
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
                function updateParam(key, val) {
                    document.getElementById('v_' + key).innerText = val;
                    fetch('/set_param', {
                        method: 'POST',
                        headers: { 'Content-Type': 'application/json' },
                        body: JSON.stringify({ key: key, value: val })
                    }).catch(err => console.log(err));
                }
                function saveParamsBtn() {
                    fetch('/save_params', { method: 'POST' })
                        .then(r => r.json())
                        .then(d => alert('参数已保存到 ' + d.file))
                        .catch(err => console.log(err));
                }
                function resetParamsBtn() {
                    if (confirm('确定恢复默认参数？')) {
                        fetch('/reset_params', { method: 'POST' })
                            .then(r => r.json())
                            .then(d => { loadParams(); alert('已恢复默认参数'); })
                            .catch(err => console.log(err));
                    }
                }
                function loadParams() {
                    fetch('/get_params').then(r => r.json()).then(d => {
                        for (var k in d) {
                            var el = document.getElementById(k);
                            var vl = document.getElementById('v_' + k);
                            if (el) el.value = d[k];
                            if (vl) vl.innerText = d[k];
                        }
                    });
                }
                window.onload = function(){ loadParams(); };
            </script>
        </head>
        <body>
            <h2>Transport Vision - Active</h2>
            <div id="status" style="margin-bottom:10px;">
                当前模式 unit=0 , target=0
            </div>
            <div style="margin-bottom:10px;">
                <button class="idle" onclick="setMode(0,0)">空闲 (unit=0)</button>
                <button class="mode1" onclick="setMode(1,0)">模式1: 物料盘三色平均 (unit=1)</button>
                <button class="mode2" onclick="setMode(2,1)">模式2: 单色识别-红 (2,1)</button>
                <button class="mode2" onclick="setMode(2,2)">模式2: 单色识别-绿 (2,2)</button>
                <button class="mode2" onclick="setMode(2,3)">模式2: 单色识别-蓝 (2,3)</button>
                <button class="mode3" onclick="setMode(3,0)">模式3: 色环粗定位 (unit=3)</button>
                <button class="mode6" onclick="setMode(6,0)">模式6: 色环细校准 (unit=6)</button>
                <button class="mode4" onclick="setMode(4,0)">模式4: 码垛定位(unit=4)</button>
                <button class="mode5" onclick="setMode(5,0)">模式5: 色环中心平均 (unit=5)</button>
                <button class="mode8" onclick="setMode(8,0)">模式8: 抓取校准+排序 (unit=8)</button>
            </div>
            <details id="tuning" style="margin:10px auto; max-width:640px; text-align:left;">
                <summary style="font-size:18px; color:#0f0; cursor:pointer;">🔧 现场调参面板 (点击展开)</summary>
                <div id=panel style="padding:10px; background:#111; border-radius:8px; max-height:70vh; overflow-y:auto;">
                <h4 style="color:#ffa500;">📐 HoughCircles 圆环检测 (影响 unit=3/5/6)</h4>
                <div>hc_param1: <span id=v_hc_param1 style="color:#0ff;">100</span>
                  <input type=range id=hc_param1 min=30 max=300 value=100 oninput="updateParam(this.id,this.value)"></div>
                <div>hc_param2: <span id=v_hc_param2 style="color:#0ff;">0.95</span>
                  <input type=range id=hc_param2 min=0.80 max=0.99 step=0.01 value=0.95 oninput="updateParam(this.id,this.value)"></div>
                <div>hc_minRadius: <span id=v_hc_minRadius style="color:#0ff;">15</span>
                  <input type=range id=hc_minRadius min=5 max=60 value=15 oninput="updateParam(this.id,this.value)"></div>
                <div>hc_maxRadius: <span id=v_hc_maxRadius style="color:#0ff;">70</span>
                  <input type=range id=hc_maxRadius min=20 max=200 value=70 oninput="updateParam(this.id,this.value)"></div>
                <div>hc_minDist: <span id=v_hc_minDist style="color:#0ff;">50</span>
                  <input type=range id=hc_minDist min=10 max=120 value=50 oninput="updateParam(this.id,this.value)"></div>
                <h4 style="color:#ff4444;">🔴 红色 HSV (unit=1/2/4/8)</h4>
                <div>H1: <span id=v_red1_H_low style="color:#f88;">156</span>-<span id=v_red1_H_high style="color:#f88;">180</span>
                  <input type=range id=red1_H_low min=140 max=180 value=156 oninput="updateParam(this.id,this.value)">
                  <input type=range id=red1_H_high min=170 max=180 value=180 oninput="updateParam(this.id,this.value)"></div>
                <div>H2: <span id=v_red2_H_low style="color:#f88;">0</span>-<span id=v_red2_H_high style="color:#f88;">6</span>
                  <input type=range id=red2_H_low min=0 max=10 value=0 oninput="updateParam(this.id,this.value)">
                  <input type=range id=red2_H_high min=0 max=10 value=6 oninput="updateParam(this.id,this.value)"></div>
                <div>S: <span id=v_red1_S_low style="color:#f88;">60</span>-<span id=v_red1_S_high style="color:#f88;">255</span>
                  <input type=range id=red1_S_low min=20 max=200 value=60 oninput="updateParam(this.id,this.value)"></div>
                <div>V: <span id=v_red1_V_low style="color:#f88;">60</span>-<span id=v_red1_V_high style="color:#f88;">255</span>
                  <input type=range id=red1_V_low min=20 max=200 value=60 oninput="updateParam(this.id,this.value)"></div>
                <h4 style="color:#4444ff;">🔵 蓝色 HSV (unit=1/2/4/8)</h4>
                <div>H: <span id=v_blue_H_low style="color:#88f;">100</span>-<span id=v_blue_H_high style="color:#88f;">124</span>
                  <input type=range id=blue_H_low min=80 max=120 value=100 oninput="updateParam(this.id,this.value)">
                  <input type=range id=blue_H_high min=110 max=140 value=124 oninput="updateParam(this.id,this.value)"></div>
                <div>S: <span id=v_blue_S_low style="color:#88f;">100</span>
                  <input type=range id=blue_S_low min=30 max=200 value=100 oninput="updateParam(this.id,this.value)"></div>
                <div>V: <span id=v_blue_V_low style="color:#88f;">45</span>
                  <input type=range id=blue_V_low min=20 max=150 value=45 oninput="updateParam(this.id,this.value)"></div>
                <h4 style="color:#44ff44;">🟢 绿色 HSV (unit=1/2/4/8)</h4>
                <div>H: <span id=v_green_H_low style="color:#8f8;">38</span>-<span id=v_green_H_high style="color:#8f8;">90</span>
                  <input type=range id=green_H_low min=20 max=60 value=38 oninput="updateParam(this.id,this.value)">
                  <input type=range id=green_H_high min=60 max=100 value=90 oninput="updateParam(this.id,this.value)"></div>
                <div>S: <span id=v_green_S_low style="color:#8f8;">80</span>
                  <input type=range id=green_S_low min=30 max=200 value=80 oninput="updateParam(this.id,this.value)"></div>
                <div>V: <span id=v_green_V_low style="color:#8f8;">45</span>
                  <input type=range id=green_V_low min=20 max=150 value=45 oninput="updateParam(this.id,this.value)"></div>
                <h4 style="color:#fff;">📏 最小面积阈值</h4>
                <div>size_1: <span id=v_size_1 style="color:#0ff;">2000</span>
                  <input type=range id=size_1 min=500 max=6000 step=100 value=2000 oninput="updateParam(this.id,this.value)"></div>
                <div>size_2: <span id=v_size_2 style="color:#0ff;">4000</span>
                  <input type=range id=size_2 min=1000 max=10000 step=100 value=4000 oninput="updateParam(this.id,this.value)"></div>
                <div>size_4: <span id=v_size_4 style="color:#0ff;">3000</span>
                  <input type=range id=size_4 min=1000 max=8000 step=100 value=3000 oninput="updateParam(this.id,this.value)"></div>
                <div>size_8: <span id=v_size_8 style="color:#0ff;">2000</span>
                  <input type=range id=size_8 min=500 max=6000 step=100 value=2000 oninput="updateParam(this.id,this.value)"></div>
                <div style="margin-top:16px; text-align:center;">
                  <button onclick="saveParamsBtn()" style="background:#2ecc71; color:#111; font-weight:bold; border:0; border-radius:4px; padding:8px 20px; font-size:15px; cursor:pointer; margin:4px;">💾 保存参数到文件</button>
                  <button onclick="resetParamsBtn()" style="background:#e74c3c; color:#fff; border:0; border-radius:4px; padding:8px 20px; font-size:15px; cursor:pointer; margin:4px;">↺ 恢复默认</button>
                </div>
                </div>
            </details>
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

@app.route('/get_params')
def get_params():
    return jsonify(params)

@app.route('/set_param', methods=['POST'])
def set_param():
    data = request.get_json(silent=True) or {}
    key = data.get('key', '')
    if key in params:
        params[key] = type(params[key])(data['value'])
        save_params()
        return jsonify(success=True, key=key, value=params[key])
    return jsonify(success=False, message='unknown key'), 400

@app.route('/save_params', methods=['POST'])
def save_params_api():
    save_params()
    return jsonify(success=True, file=str(PARAMS_FILE))

@app.route('/reset_params', methods=['POST'])
def reset_params_api():
    if PARAMS_FILE.exists():
        PARAMS_FILE.unlink()
    defaults = {
        'hc_param1': 100, 'hc_param2': 0.95,
        'hc_minRadius': 15, 'hc_maxRadius': 70, 'hc_minDist': 50,
        'red1_H_low': 156, 'red1_H_high': 180,
        'red1_S_low': 60, 'red1_S_high': 255,
        'red1_V_low': 60, 'red1_V_high': 255,
        'red2_H_low': 0, 'red2_H_high': 6,
        'red2_S_low': 60, 'red2_S_high': 255,
        'red2_V_low': 60, 'red2_V_high': 255,
        'blue_H_low': 100, 'blue_H_high': 124,
        'blue_S_low': 100, 'blue_S_high': 255,
        'blue_V_low': 45, 'blue_V_high': 255,
        'green_H_low': 38, 'green_H_high': 90,
        'green_S_low': 80, 'green_S_high': 255,
        'green_V_low': 45, 'green_V_high': 255,
        'size_1': 2000, 'size_2': 4000,
        'size_4': 3000, 'size_8': 2000,
    }
    for k, v in defaults.items():
        params[k] = v
    return jsonify(success=True)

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
        ret, buffer = cv2.imencode('.jpg', encode_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
        if not ret:
            continue
        frame_bytes = buffer.tobytes()
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
        time.sleep(0.03)

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

def start_web_server():
    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)

# ==========================================
# 6. 核心视觉主循环
# ==========================================
if __name__ == "__main__":
    load_params()

    web_thread = threading.Thread(target=start_web_server)
    web_thread.daemon = True
    web_thread.start()
    print(">>> Web推流服务已启动，请访问 http://树莓派IP:5000")

    cap = cv2.VideoCapture(0, cv2.CAP_V4L2) 
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 60)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    
    loop_counter = 0
    prev_time = time.time()
    fps_smooth = 0
    
    while True:
        success, img0 = cap.read()
        if not success:
            continue
            
        loop_counter += 1
        
        curr_time = time.time()
        dt = curr_time - prev_time
        prev_time = curr_time
        if dt > 0:
            current_fps = 1.0 / dt
            fps_smooth = 0.9 * fps_smooth + 0.1 * current_fps

        erode_hsv = None
        if unit in [1, 2, 4, 8]:
            erode_hsv = preprocess_image(img0)

        if unit == 0:
            if loop_counter % 40 == 0:
                print(f">>> [系统正常] 当前空闲 (Unit=0) | 等待电控指令...")
        else:
            if loop_counter % 20 == 0:
                print(f"【当前状态 {unit}】 指令参数 unit_target={unit_target}")

        if unit == 1:
            if loop_counter % 30 == 0:
                print(">>> 正在识别物料盘，需要同时找到红绿蓝 (Unit=1)...")
            try:
                poz_x1, poz_y1 = find_color_center(erode_hsv, 'red', params['size_1'])
                poz_x2, poz_y2 = find_color_center(erode_hsv, 'green', params['size_1'])
                poz_x3, poz_y3 = find_color_center(erode_hsv, 'blue', params['size_1'])
                if poz_x1 is not None: cv2.circle(img0, (poz_x1, poz_y1), 10, (0, 0, 255), -1)
                if poz_x2 is not None: cv2.circle(img0, (poz_x2, poz_y2), 10, (0, 255, 0), -1)
                if poz_x3 is not None: cv2.circle(img0, (poz_x3, poz_y3), 10, (255, 0, 0), -1)
                if poz_x1 is not None and poz_x2 is not None and poz_x3 is not None:
                    poz_x0 = int((poz_x1 + poz_x2 + poz_x3) / 3)
                    poz_y0 = int((poz_y1 + poz_y2 + poz_y3) / 3)
                    cv2.circle(img0, (poz_x0, poz_y0), 15, (0, 255, 255), 2)
                    z = np.array([[poz_x0], [poz_y0]], dtype=np.float32)
                    x = kalman_filter(z)
                    qx0, qy0 = int(x[0][0]), int(x[1][0])
                    cv2.circle(img0, (qx0, qy0), 5, (0, 0, 255), -1)
                    cv2.putText(img0, f"Target: ({qx0},{qy0})", (qx0 + 15, qy0), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                    xH, xL = u16_be(qx0)
                    yH, yL = u16_be(qy0)
                    FH = build_packet(0x01, [xH, xL, yH, yL])
                    try: 
                        ser.write(FH) 
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            print(f"✅ [物料盘识别] 滤波后坐标:({qx0}, {qy0}) | 已发串口: [{hex_str}]")
                    except Exception as e: 
                        print(f"❌ 串口发送失败: {e}")
            except Exception as e:
                pass

        elif unit == 2:
            color_name = {1: "红色", 2: "绿色", 3: "蓝色"}.get(unit_target, "未知")
            if loop_counter % 30 == 0:
                print(f">>> 正在搜索 {color_name} 物料 (Unit=2)...")
            try:
                poz_x0, poz_y0 = None, None
                if unit_target == 1:
                    poz_x0, poz_y0 = find_color_center(erode_hsv, 'red', params['size_2'])
                    send[2] = 0x01
                elif unit_target == 2:
                    poz_x0, poz_y0 = find_color_center(erode_hsv, 'green', params['size_2'])
                    send[2] = 0x02
                elif unit_target == 3:
                    poz_x0, poz_y0 = find_color_center(erode_hsv, 'blue', params['size_2'])
                    send[2] = 0x03
                if poz_x0 is not None and poz_y0 is not None:
                    cv2.circle(img0, (poz_x0, poz_y0), 15, (0, 255, 255), 2)
                    z = np.array([[poz_x0], [poz_y0]], dtype=np.float32)
                    x = kalman_filter(z)
                    qx0, qy0 = int(x[0][0]), int(x[1][0])
                    cv2.circle(img0, (qx0, qy0), 5, (0, 0, 255), -1)
                    cv2.putText(img0, f"Target: ({qx0},{qy0})", (qx0 + 15, qy0), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                    color = int(send[2]) & 0xFF
                    xH, xL = u16_be(qx0)
                    yH, yL = u16_be(qy0)
                    FH = build_packet(0x02, [color, xH, xL, yH, yL])
                    try: 
                        ser.write(FH) 
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            print(f"✅ [单色识别] {color_name}中心:({qx0}, {qy0}) | 已发串口: [{hex_str}]")
                    except Exception as e: 
                        print(f"❌ 串口发送失败: {e}")
            except:
                pass

        elif unit == 3:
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
                    coarse_cx = qx2
                    coarse_cy = qy2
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

        elif unit == 6:
            if loop_counter % 30 == 0:
                print(">>> 正在进行色环细校准 (Unit=6)...")
            try:
                poz_x2, poz_y2 = find_best_circle(img0)
                use_coarse = False
                if poz_x2 is not None and poz_y2 is not None:
                    if coarse_cx is not None:
                        dist = ((poz_x2 - coarse_cx)**2 + (poz_y2 - coarse_cy)**2) ** 0.5
                        if dist > 30:
                            print(f"[FineCalib] 圆环偏离粗校准中心({dist:.0f}px)，回退到粗校准坐标")
                            poz_x2, poz_y2 = coarse_cx, coarse_cy
                            use_coarse = True
                else:
                    if coarse_cx is not None:
                        poz_x2, poz_y2 = coarse_cx, coarse_cy
                        use_coarse = True
                        print("[FineCalib] 未检测到圆环，回退到粗校准坐标")
                    else:
                        poz_x2, poz_y2 = 320, 240
                        use_coarse = True
                        print("[FineCalib] 未检测到圆环，回退到摄像头中心")
                z2 = np.array([[poz_x2], [poz_y2]], dtype=np.float32)
                x2 = kalman_filter_2(z2)
                qx2, qy2 = int(x2[0][0]), int(x2[1][0])
                y_diff = 0
                cv2.circle(img0, (qx2, qy2), 6, (0, 255, 255), -1)
                color = (0, 255, 255) if not use_coarse else (0, 165, 255)
                label = "Fine" if not use_coarse else "Fallback"
                cv2.putText(img0, f"{label} Target: ({qx2},{qy2})", (qx2 + 15, qy2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                cv2.putText(img0, "Fine Calib: y_diff=0", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                xH, xL = u16_be(qx2)
                yH, yL = u16_be(qy2)
                zH, zL = i16_be(y_diff)
                FH = build_packet(0x06, [xH, xL, yH, yL, zH, zL])
                try:
                    ser.write(FH)
                    if loop_counter % 15 == 0:
                        hex_str = ' '.join([f"{b:02X}" for b in FH])
                        mode_tag = "✅" if not use_coarse else "⚠️"
                        print(f"{mode_tag} [色环细校准] 中心:({qx2}, {qy2}) | 倾斜:{y_diff} | 已发串口: [{hex_str}]")
                except Exception as e:
                    print(f"❌ 串口发送失败: {e}")
            except:
                pass

        elif unit == 4:
            if loop_counter % 30 == 0:
                print(">>> 正在进行码垛定位，寻找蓝绿红物料 (Unit=4)...")
            try:
                poz_x1, poz_y1 = find_color_center(erode_hsv, 'blue', params['size_4'])
                poz_x2, poz_y2 = find_color_center(erode_hsv, 'green', params['size_4'])
                poz_x3, poz_y3 = find_color_center(erode_hsv, 'red', params['size_4'])
                if poz_x1: cv2.circle(img0, (poz_x1, poz_y1), 10, (0, 255, 255), 2)
                if poz_x2: cv2.circle(img0, (poz_x2, poz_y2), 10, (0, 255, 255), 2)
                if poz_x3: cv2.circle(img0, (poz_x3, poz_y3), 10, (0, 255, 255), 2)
                if poz_x1 and poz_x2 and poz_x3:
                    z1 = np.array([[poz_x1], [poz_y1]], dtype=np.float32)
                    x1 = kalman_filter(z1)
                    qx1, qy1 = int(x1[0][0]), int(x1[1][0])
                    z2 = np.array([[poz_x2], [poz_y2]], dtype=np.float32)
                    x2 = kalman_filter_2(z2)
                    qx2, qy2 = int(x2[0][0]), int(x2[1][0])
                    z3 = np.array([[poz_x3], [poz_y3]], dtype=np.float32)
                    x3 = kalman_filter_3(z3)
                    qx3, qy3 = int(x3[0][0]), int(x3[1][0])
                    y_diff = qy1 - qy3
                    cv2.circle(img0, (qx1, qy1), 5, (255, 0, 0), -1)
                    cv2.circle(img0, (qx2, qy2), 5, (0, 255, 0), -1)
                    cv2.circle(img0, (qx3, qy3), 5, (0, 0, 255), -1)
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
                poz_x1, poz_y1 = find_color_center(erode_hsv, 'blue', params['size_8'])
                poz_x2, poz_y2 = find_color_center(erode_hsv, 'green', params['size_8'])
                poz_x3, poz_y3 = find_color_center(erode_hsv, 'red', params['size_8'])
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
                    cv2.circle(img0, (qx1, qy1), 5, (255, 0, 0), -1)
                    cv2.circle(img0, (qx2, qy2), 5, (0, 255, 0), -1)
                    cv2.circle(img0, (qx3, qy3), 5, (0, 0, 255), -1)
                    cv2.line(img0, (left_x, left_y), (right_x, right_y), (255, 255, 255), 2)
                    cv2.circle(img0, (middle_x, middle_y), 15, (0, 0, 255), 3)
                    order_map = {1: "RGB", 2: "RBG", 3: "GRB", 4: "GBR", 5: "BRG", 6: "BGR"}
                    order_str = order_map.get(order, "Unknown")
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

        cv2.putText(img0, f"FPS: {int(fps_smooth)} Unit: {unit}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        with frame_lock:
            shared_frame = img0.copy()
