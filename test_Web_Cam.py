# 2025年工创赛智能物流搬运赛道--西安理工大学塔吊结构--视觉部分开源(Web推流版)
# 时间：2025/8/14 版本号：1.0 + Web架构重构

import cv2
import numpy as np
import serial
import threading
import time
import json
from datetime import datetime
from pathlib import Path
from flask import Flask, Response, request, jsonify
from werkzeug.serving import make_server

from camera import VideoStream
from config import CameraConfig, CalibrationConfig, VisionRuntimeConfig

# ==========================================
# 1. 基础配置与全局变量
# ==========================================
# 串口变量
receive = [0, 0, 0, 0]
send = [0x66, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
unit = 0
unit_target = 1
fps_count = 0

# 串口运行参数与状态
SERIAL_PORT = "/dev/ttyAMA10"
SERIAL_BAUD = 115200
SERIAL_TIMEOUT = 0.01
SERIAL_REOPEN_COOLDOWN = 0.5
SEND_INTERVAL = 0.02

ser = None
serial_lock = threading.Lock()
next_reopen_time = 0.0
last_open_error_log_time = 0.0
last_recv_error_log_time = 0.0
last_tx_error_log_time = 0.0
last_out_of_range_log_time = 0.0

latest_packet = None
latest_packet_seq = 0
latest_packet_lock = threading.Lock()

# Web 推流共享画面与线程锁
shared_frame = None
frame_lock = threading.Lock()
shutdown_event = threading.Event()

serial_rx_thread = None
serial_tx_thread = None
web_thread = None
web_server = None

boot_start_time = time.perf_counter()
boot_log_file = None
first_packet_logged = False
first_frame_logged = False


def init_boot_log():
    global boot_log_file
    if not VisionRuntimeConfig.LOG_BOOT_EVENTS:
        return
    log_dir = Path(VisionRuntimeConfig.BOOT_LOG_DIR)
    log_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = log_dir / f"boot_{timestamp}.log"
    boot_log_file = open(log_path, "a", encoding="utf-8", buffering=1)
    boot_log(f"启动日志文件: {log_path}")


def boot_log(message):
    elapsed_ms = (time.perf_counter() - boot_start_time) * 1000.0
    line = f"[BOOT +{elapsed_ms:8.1f}ms] {message}"
    print(line)
    if boot_log_file is not None:
        try:
            boot_log_file.write(line + "\n")
            boot_log_file.flush()
        except Exception:
            pass


class CameraUndistorter:
    """运行时相机畸变矫正器。"""

    def __init__(self, calibration_file):
        self.calibration_file = Path(calibration_file)
        self.camera_matrix = None
        self.dist_coeffs = None
        self.image_size = None
        self.map1 = None
        self.map2 = None
        self.enabled = False
        self.status = "OFF"
        self.size_warning_logged = False
        self._load()

    def _load(self):
        if not self.calibration_file.exists():
            print(f"[Calibration] 未找到标定文件: {self.calibration_file}，将使用原始画面")
            self.status = "OFF"
            return

        try:
            with np.load(str(self.calibration_file)) as data:
                self.camera_matrix = data["camera_matrix"]
                self.dist_coeffs = data["dist_coeffs"]
                self.image_size = tuple(int(v) for v in data["image_size"])
            self.enabled = True
            self.status = "READY"
            print(
                f"[Calibration] 已加载畸变矫正参数: {self.calibration_file}, "
                f"分辨率={self.image_size}"
            )
        except Exception as e:
            print(f"[Calibration] 标定文件加载失败: {e}，将使用原始画面")
            self.enabled = False
            self.status = "OFF"

    def apply(self, frame):
        if not self.enabled or frame is None:
            return frame

        frame_size = (frame.shape[1], frame.shape[0])
        if frame_size != self.image_size:
            self.status = "SKIP"
            if not self.size_warning_logged:
                print(
                    f"[Calibration] 当前画面分辨率 {frame_size} 与标定分辨率 "
                    f"{self.image_size} 不一致，已跳过畸变矫正"
                )
                self.size_warning_logged = True
            return frame

        if self.map1 is None or self.map2 is None:
            self.map1, self.map2 = cv2.initUndistortRectifyMap(
                self.camera_matrix,
                self.dist_coeffs,
                None,
                self.camera_matrix,
                frame_size,
                cv2.CV_16SC2,
            )
            print("[Calibration] 畸变矫正已启用")

        self.status = "ON"
        return cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)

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


runtime_state = {
    "mode": (None, None),
    "lost_frames": 0,
    "last_filter_point": None,
    "frame_size_warned": False,
    "warmup_active": True,
    "pending_point": None,
    "pending_count": 0,
    "frame_candidate_seen": False,
    "last_sent": {
        "unit": None,
        "target": None,
        "x": None,
        "y": None,
        "z": 0,
        "dx": None,
        "dy": None,
    },
}


TRACKING_UNITS = {1, 2, 3, 4, 5, 6, 8}


def needs_target_tracking(current_unit):
    return int(current_unit) in TRACKING_UNITS


def reset_warmup_state(active=None):
    if active is None:
        active = runtime_state["warmup_active"]
    runtime_state["warmup_active"] = bool(active)
    runtime_state["pending_point"] = None
    runtime_state["pending_count"] = 0


def _reset_one_kalman(kf):
    center = np.array(
        [[VisionRuntimeConfig.CENTER_X], [VisionRuntimeConfig.CENTER_Y]],
        dtype=np.float32,
    )
    kf.statePre = center.copy()
    kf.statePost = center.copy()
    kf.errorCovPre = np.eye(2, dtype=np.float32)
    kf.errorCovPost = np.eye(2, dtype=np.float32)


def reset_kalman_filters():
    global last_measurement, current_measurement, last_prediction, current_prediction
    global last_measurement_2, current_measurement_2, last_prediction_2, current_prediction_2
    global last_measurement_3, current_measurement_3, last_prediction_3, current_prediction_3

    _reset_one_kalman(kalman)
    _reset_one_kalman(kalman_2)
    _reset_one_kalman(kalman_3)

    center = np.array(
        [[VisionRuntimeConfig.CENTER_X], [VisionRuntimeConfig.CENTER_Y]],
        dtype=np.float32,
    )
    last_measurement = current_measurement = center.copy()
    last_prediction = current_prediction = center.copy()
    last_measurement_2 = current_measurement_2 = center.copy()
    last_prediction_2 = current_prediction_2 = center.copy()
    last_measurement_3 = current_measurement_3 = center.copy()
    last_prediction_3 = current_prediction_3 = center.copy()


def handle_mode_change(current_unit, current_target):
    mode = (int(current_unit), int(current_target))
    if runtime_state["mode"] != mode:
        runtime_state["mode"] = mode
        runtime_state["lost_frames"] = 0
        runtime_state["last_filter_point"] = None
        reset_warmup_state(active=needs_target_tracking(current_unit))
        reset_kalman_filters()
        print(f"[Vision] 模式切换，已重置滤波: unit={mode[0]}, target={mode[1]}")


def check_expected_frame_size(frame):
    expected = (VisionRuntimeConfig.EXPECTED_WIDTH, VisionRuntimeConfig.EXPECTED_HEIGHT)
    actual = (frame.shape[1], frame.shape[0])
    if actual != expected:
        if not runtime_state["frame_size_warned"]:
            print(f"[Vision] 警告: 当前分辨率 {actual} != 期望 {expected}")
            runtime_state["frame_size_warned"] = True
        return False
    return True


def normalize_z(z_value):
    z_value = int(z_value)
    if abs(z_value) <= VisionRuntimeConfig.Z_DEADZONE:
        return 0
    return int(np.clip(z_value, -VisionRuntimeConfig.Z_LIMIT, VisionRuntimeConfig.Z_LIMIT))


def point_in_expected_frame(x, y):
    x = int(x)
    y = int(y)
    return (
        0 <= x < VisionRuntimeConfig.EXPECTED_WIDTH
        and 0 <= y < VisionRuntimeConfig.EXPECTED_HEIGHT
    )


def pass_initial_stability_gate(x, y):
    point = np.array([int(x), int(y)], dtype=np.float32)
    required = VisionRuntimeConfig.INITIAL_STABLE_FRAMES
    tolerance = VisionRuntimeConfig.INITIAL_STABLE_TOLERANCE
    pending_point = runtime_state["pending_point"]

    runtime_state["frame_candidate_seen"] = True
    if pending_point is None:
        runtime_state["pending_point"] = point
        runtime_state["pending_count"] = 1
        return False

    jump = float(np.linalg.norm(point - pending_point))
    if jump > tolerance:
        runtime_state["pending_point"] = point
        runtime_state["pending_count"] = 1
        return False

    runtime_state["pending_point"] = point
    runtime_state["pending_count"] += 1
    if runtime_state["pending_count"] < required:
        return False

    reset_warmup_state(active=False)
    print(f"[Vision] 首发稳定门槛通过，开始发送目标: {required} 帧")
    return True


def should_send_target(x, y):
    point = np.array([int(x), int(y)], dtype=np.float32)
    last_point = runtime_state["last_filter_point"]
    if last_point is not None:
        jump = float(np.linalg.norm(point - last_point))
        if jump > VisionRuntimeConfig.MAX_COORD_JUMP:
            print(f"[Vision] 跳变过大，跳过本帧发送: jump={jump:.1f}, point=({int(x)}, {int(y)})")
            return False
    return True


def record_sent_target(current_unit, current_target, x, y, z=0):
    x = int(x)
    y = int(y)
    z = int(z)
    runtime_state["last_filter_point"] = np.array([x, y], dtype=np.float32)
    runtime_state["lost_frames"] = 0
    runtime_state["last_sent"] = {
        "unit": int(current_unit),
        "target": int(current_target),
        "x": x,
        "y": y,
        "z": z,
        "dx": x - VisionRuntimeConfig.CENTER_X,
        "dy": y - VisionRuntimeConfig.CENTER_Y,
    }


def send_target_packet(packet_task, payload, x, y, z=0):
    global last_out_of_range_log_time
    x = int(x)
    y = int(y)

    if not point_in_expected_frame(x, y):
        if runtime_state["warmup_active"]:
            reset_warmup_state(active=True)
        now = time.time()
        if now - last_out_of_range_log_time > 1.0:
            print(f"[Vision] 候选目标越界，已丢弃本帧: point=({x}, {y})")
            last_out_of_range_log_time = now
        return None

    if needs_target_tracking(unit) and runtime_state["warmup_active"]:
        if not pass_initial_stability_gate(x, y):
            return None

    if not should_send_target(x, y):
        return None

    packet = build_packet(packet_task, payload)
    if safe_send_packet(packet):
        record_sent_target(unit, unit_target, x, y, z)
        return packet
    return None


def finish_frame_tracking(sent_this_frame, current_unit):
    if sent_this_frame or current_unit == 0:
        if current_unit == 0:
            runtime_state["lost_frames"] = 0
        return

    if runtime_state["warmup_active"] and runtime_state["frame_candidate_seen"]:
        runtime_state["lost_frames"] = 0
        return

    if runtime_state["warmup_active"] and needs_target_tracking(current_unit):
        reset_warmup_state(active=True)

    runtime_state["lost_frames"] += 1
    if runtime_state["lost_frames"] == VisionRuntimeConfig.TARGET_LOST_RESET_FRAMES:
        runtime_state["last_filter_point"] = None
        reset_warmup_state(active=needs_target_tracking(current_unit))
        reset_kalman_filters()
        print(f"[Vision] 连续 {runtime_state['lost_frames']} 帧未发送目标，已重置滤波")
    elif runtime_state["lost_frames"] > VisionRuntimeConfig.TARGET_LOST_RESET_FRAMES:
        runtime_state["lost_frames"] = VisionRuntimeConfig.TARGET_LOST_RESET_FRAMES


def draw_text_with_outline(frame, text, pos, scale=0.55, color=(255, 255, 255)):
    cv2.putText(frame, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3)
    cv2.putText(frame, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1)


def draw_debug_overlay(frame, fps, calib_status, frame_size_ok):
    if not VisionRuntimeConfig.DEBUG_OVERLAY:
        return

    cx = VisionRuntimeConfig.CENTER_X
    cy = VisionRuntimeConfig.CENTER_Y
    cv2.line(frame, (cx - 18, cy), (cx + 18, cy), (0, 255, 255), 1)
    cv2.line(frame, (cx, cy - 18), (cx, cy + 18), (0, 255, 255), 1)
    cv2.circle(frame, (cx, cy), 3, (0, 255, 255), -1)

    last = runtime_state["last_sent"]
    sent_text = "Last: --"
    if last["x"] is not None and last["y"] is not None:
        sent_text = f"Last: ({last['x']},{last['y']}) d({last['dx']},{last['dy']}) z={last['z']}"

    warmup_text = "Warmup:OFF"
    if runtime_state["warmup_active"] and needs_target_tracking(unit):
        warmup_text = (
            f"Warmup:{runtime_state['pending_count']}/"
            f"{VisionRuntimeConfig.INITIAL_STABLE_FRAMES}"
        )

    size_text = "Size OK" if frame_size_ok else "Size WARN"
    x0 = max(330, frame.shape[1] - 300)
    draw_text_with_outline(frame, f"FPS:{int(fps)} Unit:{unit} Target:{unit_target}", (x0, 24))
    draw_text_with_outline(frame, f"Calib:{calib_status} {size_text}", (x0, 48))
    draw_text_with_outline(frame, sent_text, (x0, 72))
    draw_text_with_outline(frame, f"Center:({cx},{cy}) Lost:{runtime_state['lost_frames']}", (x0, 96))
    draw_text_with_outline(frame, warmup_text, (x0, 120))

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

def close_serial_port():
    global ser
    with serial_lock:
        try:
            if ser is not None and ser.is_open:
                ser.close()
        except Exception:
            pass
        finally:
            ser = None

def open_serial_port(force=False):
    global ser, next_reopen_time, last_open_error_log_time
    now = time.time()
    if not force and now < next_reopen_time:
        return False

    with serial_lock:
        if ser is not None and ser.is_open:
            return True
        try:
            ser = serial.Serial(
                port=SERIAL_PORT,
                baudrate=SERIAL_BAUD,
                timeout=SERIAL_TIMEOUT,
                write_timeout=0
            )
            print(f"[Serial] 串口已打开: {SERIAL_PORT} @ {SERIAL_BAUD}")
            return True
        except Exception as e:
            ser = None
            next_reopen_time = now + SERIAL_REOPEN_COOLDOWN
            if now - last_open_error_log_time > 1.0:
                print(f"[Serial] 打开失败，将重试: {e}")
                last_open_error_log_time = now
            return False

def safe_send_packet(data_bytes):
    global latest_packet, latest_packet_seq, first_packet_logged
    if not data_bytes:
        return False

    # 视觉线程只覆盖最新包，不直接写串口
    with latest_packet_lock:
        latest_packet = bytes(data_bytes)
        latest_packet_seq += 1
    if not first_packet_logged:
        first_packet_logged = True
        boot_log("首个目标包已入发送队列")
    return True

def uart_send_process():
    global next_reopen_time, last_tx_error_log_time
    last_sent_seq = -1

    while not shutdown_event.is_set():
        if not open_serial_port():
            time.sleep(SEND_INTERVAL)
            continue

        with latest_packet_lock:
            packet = latest_packet
            packet_seq = latest_packet_seq

        # 没有新包时不发送，等待下一周期
        if packet is None or packet_seq == last_sent_seq:
            time.sleep(SEND_INTERVAL)
            continue

        need_reopen = False
        tx_error = None

        with serial_lock:
            if ser is None or (not ser.is_open):
                need_reopen = True
            else:
                try:
                    # 丢弃还未发出的旧数据，仅保留最新包
                    if ser.out_waiting > 0:
                        ser.reset_output_buffer()
                    ser.write(packet)
                    last_sent_seq = packet_seq
                except Exception as e:
                    tx_error = e
                    need_reopen = True

        if need_reopen:
            now = time.time()
            if tx_error is not None and (now - last_tx_error_log_time > 1.0):
                print(f"❌ 串口发送线程异常: {tx_error}")
                last_tx_error_log_time = now
            close_serial_port()
            next_reopen_time = now + SERIAL_REOPEN_COOLDOWN

        shutdown_event.wait(SEND_INTERVAL)

def uart_process():
    global receive, unit, unit_target, next_reopen_time, last_recv_error_log_time
    while not shutdown_event.is_set():
        if not open_serial_port():
            time.sleep(SEND_INTERVAL)
            continue
        try:
            with serial_lock:
                if ser is None or (not ser.is_open):
                    continue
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
            now = time.time()
            if now - last_recv_error_log_time > 1.0:
                print(f"[Serial] 接收线程异常: {e}")
                last_recv_error_log_time = now
            close_serial_port()
            next_reopen_time = now + SERIAL_REOPEN_COOLDOWN
            time.sleep(0.05)


def start_serial_threads():
    global serial_rx_thread, serial_tx_thread
    shutdown_event.clear()
    open_serial_port(force=True)

    serial_rx_thread = threading.Thread(target=uart_process, name="serial-rx")
    serial_rx_thread.start()

    serial_tx_thread = threading.Thread(target=uart_send_process, name="serial-tx")
    serial_tx_thread.start()


def stop_serial_threads():
    global serial_rx_thread, serial_tx_thread
    shutdown_event.set()
    close_serial_port()

    for thread in (serial_rx_thread, serial_tx_thread):
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

    serial_rx_thread = None
    serial_tx_thread = None

# ---- 在线调参系统 ----
params = {
    # ---- HoughCircles 圆环检测 (影响 unit=3/5/6) ----
    'hc_param1': 100,
    'hc_param2': 0.95,
    'hc_minRadius': 15,
    'hc_maxRadius': 70,
    'hc_minDist': 50,
    # ---- 红色 HSV(两段) ----
    'red1_H_low': 156, 'red1_H_high': 180,
    'red1_S_low': 60,  'red1_S_high': 255,
    'red1_V_low': 60,  'red1_V_high': 255,
    'red2_H_low': 0,   'red2_H_high': 6,
    'red2_S_low': 60,  'red2_S_high': 255,
    'red2_V_low': 60,  'red2_V_high': 255,
    # ---- 蓝色 HSV ----
    'blue_H_low': 100, 'blue_H_high': 124,
    'blue_S_low': 100, 'blue_S_high': 255,
    'blue_V_low': 45,  'blue_V_high': 255,
    # ---- 绿色 HSV ----
    'green_H_low': 38,  'green_H_high': 90,
    'green_S_low': 80,  'green_S_high': 255,
    'green_V_low': 45,  'green_V_high': 255,
    # ---- 各模式最小面积阈值 ----
    'size_1': 2000,
    'size_2': 4000,
    'size_4': 3000,
    'size_8': 2000,
}

# 粗校准中间环坐标（供 unit=6 色环细校准做空间约束）
coarse_cx = None
coarse_cy = None

# 用户调参持久化文件
PARAMS_FILE = Path("user_params.json")


def save_params():
    try:
        with open(PARAMS_FILE, "w", encoding="utf-8") as f:
            json.dump(params, f, indent=2)
    except Exception as e:
        print(f"[Params] 保存失败: {e}")


def load_params():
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
# 4. 视觉处理函数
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
    
    # 移除了 imshow
    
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


def find_best_circle(img):
    """unit=6 细校准：找最佳圆环中心"""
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
                <button class="mode4" onclick="setMode(4,0)">模式4: 码垛定位 (unit=4)</button>
                <button class="mode5" onclick="setMode(5,0)">模式5: 色环中心平均 (unit=5)</button>
                <button class="mode8" onclick="setMode(8,0)">模式8: 抓取校准+排序 (unit=8)</button>
            </div>
            <details id="tuning" style="margin:10px auto; max-width:640px; text-align:left;">
                <summary style="font-size:18px; color:#0f0; cursor:pointer;">🔧 现场调参面板 (点击展开)</summary>
                <div id=panel style="padding:10px; background:#111; border-radius:8px; max-height:70vh; overflow-y:auto;">
                <h4 style="color:#ffa500;">📐 HoughCircles 圆环检测 (unit=3/5/6)</h4>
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
    while not shutdown_event.is_set():
        encode_frame = None
        with frame_lock:
            if shared_frame is not None:
                encode_frame = shared_frame.copy()

        if encode_frame is None:
            shutdown_event.wait(0.01)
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
        shutdown_event.wait(0.03)

@app.route('/video_feed')
def video_feed():
    return Response(generate_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

class WebServerThread(threading.Thread):
    def __init__(self):
        super().__init__(name="web-server")
        self.server = make_server('0.0.0.0', 5000, app, threaded=True)
        self.server.timeout = 0.5

    def run(self):
        self.server.serve_forever(poll_interval=0.2)

    def shutdown(self):
        self.server.shutdown()
        self.server.server_close()


def start_web_server():
    global web_thread, web_server
    web_server = WebServerThread()
    web_thread = web_server
    web_thread.start()


def stop_web_server():
    global web_thread, web_server
    print("[System] 正在停止 Web 服务...")
    try:
        if web_server is not None:
            web_server.shutdown()
    except Exception as e:
        print(f"[System] Web 服务停止时出现异常: {e}")
    if web_thread is not None and web_thread.is_alive():
        web_thread.join(timeout=1.5)
        if web_thread.is_alive():
            print("[System] 警告: Web 服务停止超时，继续后续清理")
        else:
            print("[System] Web 服务已停止")
    else:
        print("[System] Web 服务已停止")
    web_server = None
    web_thread = None

# ==========================================
# 6. 核心视觉主循环
# ==========================================
if __name__ == "__main__":
    video = None
    try:
        load_params()
        init_boot_log()
        boot_log("程序启动")
        start_serial_threads()
        boot_log("串口线程已启动")
        start_web_server()
        boot_log("Web 推流线程已启动")
        print(">>> Web推流服务已启动，请访问 http://树莓派IP:5000")

        # 强制 V4L2 驱动，开启 MJPG 格式，设置无延迟缓冲
        video = VideoStream(
            camera_id=CameraConfig.CAMERA_ID,
            width=CameraConfig.WIDTH,
            height=CameraConfig.HEIGHT,
            fps=60,
            buffer_size=1,
            fourcc=CameraConfig.FOURCC,
        )

        if not video.start():
            print("[Camera] Web主程序摄像头启动失败")
            raise SystemExit(1)
        boot_log("摄像头已启动")

        undistorter = CameraUndistorter(CalibrationConfig.OUTPUT_FILE)
        
        loop_counter = 0
        prev_time = time.time()
        fps_smooth = 0
        
        while not shutdown_event.is_set():
            success, img0 = video.read()
            if not success:
                shutdown_event.wait(0.005)
                continue

            if not first_frame_logged:
                first_frame_logged = True
                boot_log("首帧采集成功")

            frame_size_ok = check_expected_frame_size(img0)

            # 使用标定结果矫正畸变；若无标定文件或分辨率不匹配，会自动回退到原图。
            img0 = undistorter.apply(img0)
            handle_mode_change(unit, unit_target)
            runtime_state["frame_candidate_seen"] = False
            sent_this_frame = False

            loop_counter += 1
            
            # 计算并绘制实时 FPS（仅绘制在推流画面上，不影响算法）
            curr_time = time.time()
            dt = curr_time - prev_time
            prev_time = curr_time
            if dt > 0:
                current_fps = 1.0 / dt
                fps_smooth = 0.9 * fps_smooth + 0.1 * current_fps

            # 【核心新增】：如果是需要识别颜色的模式，全图只做一次预处理！
            erode_hsv = None
            if unit in [1, 2, 4, 8]:
                erode_hsv = preprocess_image(img0)

            # ---------------- 原版业务逻辑开始 ----------------
            if unit == 0:
                if loop_counter % 10 == 0:
                    print(f">>> [系统正常] 当前空闲 (Unit=0) | 等待电控指令...")
            else:
                if loop_counter % 10 == 0:
                    print(f"【当前状态 {unit}】 指令参数 unit_target={unit_target}")

            if unit == 1:
                # 防止刷屏，限制一下基础的打印频率
                if loop_counter % 1 == 0:
                    print(">>> 正在识别物料盘，需要同时找到红绿蓝 (Unit=1)...")
                try:
                    poz_x1, poz_y1 = find_color_center(erode_hsv, 'red', 2000)
                    poz_x2, poz_y2 = find_color_center(erode_hsv, 'green', 2000)
                    poz_x3, poz_y3 = find_color_center(erode_hsv, 'blue', 2000)

                    if poz_x1 is not None:
                        cv2.circle(img0, (poz_x1, poz_y1), 10, (0, 0, 255), -1)
                    if poz_x2 is not None:
                        cv2.circle(img0, (poz_x2, poz_y2), 10, (0, 255, 0), -1)
                    if poz_x3 is not None:
                        cv2.circle(img0, (poz_x3, poz_y3), 10, (255, 0, 0), -1)

                    if poz_x1 is not None and poz_x2 is not None and poz_x3 is not None:
                        poz_x0 = int((poz_x1 + poz_x2 + poz_x3) / 3)
                        poz_y0 = int((poz_y1 + poz_y2 + poz_y3) / 3)

                        cv2.circle(img0, (poz_x0, poz_y0), 15, (0, 255, 255), 2)

                        z = np.array([[poz_x0], [poz_y0]], dtype=np.float32)
                        x = kalman_filter(z)
                        qx0, qy0 = int(x[0][0]), int(x[1][0])

                        cv2.circle(img0, (qx0, qy0), 5, (0, 0, 255), -1)
                        cv2.putText(img0, f"Target: ({qx0},{qy0})", (qx0 + 15, qy0),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

                        xH, xL = u16_be(qx0)
                        yH, yL = u16_be(qy0)
                        FH = send_target_packet(0x01, [xH, xL, yH, yL], qx0, qy0)

                        if FH is not None:
                            sent_this_frame = True
                            if loop_counter % 1 == 0:
                                hex_str = ' '.join([f"{b:02X}" for b in FH])
                                print(f"✅ [物料盘识别] 滤波后坐标:({qx0}, {qy0}) | 已发串口: [{hex_str}]")
                except Exception:
                    pass

            elif unit == 2:
                color_name = {1: "红色", 2: "绿色", 3: "蓝色"}.get(unit_target, "未知")

                if loop_counter % 1 == 0:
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
                        cv2.putText(img0, f"Target: ({qx0},{qy0})", (qx0 + 15, qy0),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

                        color = int(send[2]) & 0xFF
                        xH, xL = u16_be(qx0)
                        yH, yL = u16_be(qy0)
                        FH = send_target_packet(0x02, [color, xH, xL, yH, yL], qx0, qy0)

                        if FH is not None:
                            sent_this_frame = True
                            if loop_counter % 1 == 0:
                                hex_str = ' '.join([f"{b:02X}" for b in FH])
                                print(f"✅ [单色识别] {color_name}中心:({qx0}, {qy0}) | 已发串口: [{hex_str}]")
                except Exception:
                    pass

            elif unit == 3:
                if loop_counter % 10 == 0:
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

                        y_diff = normalize_z(qy1 - qy3)
                        coarse_cx = qx2
                        coarse_cy = qy2

                        cv2.putText(img0, f"Diff(L-R): {y_diff}", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

                        xH, xL = u16_be(qx2)
                        yH, yL = u16_be(qy2)
                        zH, zL = i16_be(y_diff)
                        FH = send_target_packet(0x03, [xH, xL, yH, yL, zH, zL], qx2, qy2, y_diff)

                        if FH is not None:
                            sent_this_frame = True
                            if loop_counter % 1 == 0:
                                hex_str = ' '.join([f"{b:02X}" for b in FH])
                                print(f"✅ [色环定位] 中心:({qx2}, {qy2}) | 倾斜:{y_diff} | 已发串口: [{hex_str}]")
                except Exception:
                    pass

            elif unit == 4:
                if loop_counter % 1 == 0:
                    print(">>> 正在进行码垛定位，寻找蓝绿红物料 (Unit=4)...")
                try:
                    poz_x1, poz_y1 = find_color_center(erode_hsv, 'blue', params['size_4'])
                    poz_x2, poz_y2 = find_color_center(erode_hsv, 'green', params['size_4'])
                    poz_x3, poz_y3 = find_color_center(erode_hsv, 'red', params['size_4'])

                    if poz_x1:
                        cv2.circle(img0, (poz_x1, poz_y1), 10, (0, 255, 255), 2)
                    if poz_x2:
                        cv2.circle(img0, (poz_x2, poz_y2), 10, (0, 255, 255), 2)
                    if poz_x3:
                        cv2.circle(img0, (poz_x3, poz_y3), 10, (0, 255, 255), 2)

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

                        y_diff = normalize_z(qy1 - qy3)

                        cv2.circle(img0, (qx1, qy1), 5, (255, 0, 0), -1)
                        cv2.circle(img0, (qx2, qy2), 5, (0, 255, 0), -1)
                        cv2.circle(img0, (qx3, qy3), 5, (0, 0, 255), -1)
                        cv2.line(img0, (qx1, qy1), (qx3, qy3), (255, 255, 255), 2)

                        cv2.putText(img0, f"Diff(B-R): {y_diff}", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
                        cv2.putText(img0, f"Target(G): ({qx2},{qy2})", (qx2 + 15, qy2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                        xH, xL = u16_be(qx2)
                        yH, yL = u16_be(qy2)
                        zH, zL = i16_be(y_diff)
                        FH = send_target_packet(0x04, [xH, xL, yH, yL, zH, zL], qx2, qy2, y_diff)

                        if FH is not None:
                            sent_this_frame = True
                            if loop_counter % 1 == 0:
                                hex_str = ' '.join([f"{b:02X}" for b in FH])
                                print(f"✅ [码垛定位] 基准(绿):({qx2}, {qy2}) | 倾斜差:{y_diff} | 已发串口: [{hex_str}]")
                except Exception:
                    pass

            elif unit == 5:
                if loop_counter % 1 == 0:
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
                        FH = send_target_packet(0x05, [xH, xL, yH, yL], qx0, qy0)
                        if FH is not None:
                            sent_this_frame = True
                            if loop_counter % 15 == 0:
                                hex_str = ' '.join([f"{b:02X}" for b in FH])
                                print(f"✅ [物料盘] 中心:({qx0}, {qy0}) | 已发串口: [{hex_str}]")
                except Exception:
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
                    y_diff = normalize_z(0)
                    cv2.circle(img0, (qx2, qy2), 6, (0, 255, 255), -1)
                    color = (0, 255, 255) if not use_coarse else (0, 165, 255)
                    label = "Fine" if not use_coarse else "Fallback"
                    cv2.putText(img0, f"{label} Target: ({qx2},{qy2})", (qx2 + 15, qy2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                    cv2.putText(img0, "Fine Calib: y_diff=0", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                    xH, xL = u16_be(qx2)
                    yH, yL = u16_be(qy2)
                    zH, zL = i16_be(y_diff)
                    FH = send_target_packet(0x06, [xH, xL, yH, yL, zH, zL], qx2, qy2, y_diff)
                    if FH is not None:
                        sent_this_frame = True
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            mode_tag = "✅" if not use_coarse else "⚠️"
                            print(f"{mode_tag} [色环细校准] 中心:({qx2}, {qy2}) | 倾斜:{y_diff} | 已发串口: [{hex_str}]")
                except Exception:
                    pass

            elif unit == 8:
                if loop_counter % 1 == 0:
                    print(">>> 正在进行抓取校准与排序，寻找蓝绿红物料 (Unit=8)...")
                try:
                    poz_x1, poz_y1 = find_color_center(erode_hsv, 'blue', params['size_8'])
                    poz_x2, poz_y2 = find_color_center(erode_hsv, 'green', params['size_8'])
                    poz_x3, poz_y3 = find_color_center(erode_hsv, 'red', params['size_8'])

                    if poz_x1:
                        cv2.circle(img0, (poz_x1, poz_y1), 10, (0, 255, 255), 2)
                    if poz_x2:
                        cv2.circle(img0, (poz_x2, poz_y2), 10, (0, 255, 255), 2)
                    if poz_x3:
                        cv2.circle(img0, (poz_x3, poz_y3), 10, (0, 255, 255), 2)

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

                        y_diff = normalize_z(left_y - right_y)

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
                        FH = send_target_packet(
                            0x08,
                            [xH, xL, yH, yL, zH, zL, order_val],
                            middle_x,
                            middle_y,
                            y_diff,
                        )

                        if FH is not None:
                            sent_this_frame = True
                            if loop_counter % 1 == 0:
                                hex_str = ' '.join([f"{b:02X}" for b in FH])
                                print(f"✅ [抓取校准] 顺序:{order_str} | 中心:({middle_x}, {middle_y}) | 倾斜:{y_diff} | 已发串口: [{hex_str}]")
                except Exception:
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
                    y_diff = normalize_z(0)
                    cv2.circle(img0, (qx2, qy2), 6, (0, 255, 255), -1)
                    color = (0, 255, 255) if not use_coarse else (0, 165, 255)
                    label = "Fine" if not use_coarse else "Fallback"
                    cv2.putText(img0, f"{label} Target: ({qx2},{qy2})", (qx2 + 15, qy2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                    cv2.putText(img0, "Fine Calib: y_diff=0", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
                    xH, xL = u16_be(qx2)
                    yH, yL = u16_be(qy2)
                    zH, zL = i16_be(y_diff)
                    FH = send_target_packet(0x06, [xH, xL, yH, yL, zH, zL], qx2, qy2, y_diff)
                    if FH is not None:
                        sent_this_frame = True
                        if loop_counter % 15 == 0:
                            hex_str = ' '.join([f"{b:02X}" for b in FH])
                            mode_tag = "✅" if not use_coarse else "⚠️"
                            print(f"{mode_tag} [色环细校准] 中心:({qx2}, {qy2}) | 倾斜:{y_diff} | 已发串口: [{hex_str}]")
                except Exception:
                    pass

            # ---------------- 原版业务逻辑结束 ----------------
            finish_frame_tracking(sent_this_frame, unit)
            draw_debug_overlay(img0, fps_smooth, undistorter.status, frame_size_ok)

            # 【核心交接点】：将处理完的画面安全交给 Web 推流线程
            with frame_lock:
                shared_frame = img0.copy()
    except KeyboardInterrupt:
        print("\n[System] 收到 Ctrl+C，正在优雅退出...")
    finally:
        shutdown_event.set()
        stop_web_server()
        if video is not None:
            print("[System] 正在停止摄像头...")
            try:
                video.stop()
                print("[System] 摄像头已停止")
            except Exception as e:
                print(f"[Camera] 停止时出现异常: {e}")
        print("[System] 正在关闭串口...")
        stop_serial_threads()
        if boot_log_file is not None:
            try:
                boot_log("程序退出")
                boot_log_file.close()
            except Exception:
                pass
        print("[System] 串口已关闭，程序已退出")
