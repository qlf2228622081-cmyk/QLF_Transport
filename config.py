#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
项目配置文件
============

所有可调参数都集中在这里，方便修改
"""
# 导出常用配置
import cv2
import numpy as np
# ════════════════════════════════════════════════════════════════════
# 串口配置
# ════════════════════════════════════════════════════════════════════
class SerialConfig:
    """串口配置"""
    PORT = '/dev/ttyAMA10'      # 串口端口
    BAUDRATE = 115200           # 波特率
    TIMEOUT = 1.0               # 超时时间（秒）


# ════════════════════════════════════════════════════════════════════
# 摄像头配置
# ════════════════════════════════════════════════════════════════════
class CameraConfig:
    """摄像头配置"""
    CAMERA_ID = 0               # 摄像头ID
    WIDTH = 640                 # 画面宽度
    HEIGHT = 480                # 画面高度
    FPS = 20                    # 帧率
    BUFFER_SIZE = 2             # 帧缓冲区大小
    FOURCC = 'MJPG'             # 视频编码格式


# ════════════════════════════════════════════════════════════════════
# 相机标定配置
# ════════════════════════════════════════════════════════════════════
class CalibrationConfig:
    """相机畸变矫正标定配置"""
    CHESSBOARD_SIZE = (10, 7)             # 棋盘格内角点数量
    SQUARE_SIZE_MM = 15.0                # 棋盘格单格边长(mm)
    IMAGE_DIR = "Calibrate_Images"       # 标定图片目录
    IMAGE_EXTENSIONS = (".jpg", ".jpeg", ".png")
    OUTPUT_FILE = "camera_calibration.npz"
    MIN_VALID_IMAGES = 8                 # 最少有效标定图片数量
    MAX_REPROJECTION_ERROR = 1.0         # 最大允许重投影误差(像素)


# ════════════════════════════════════════════════════════════════════
# 视觉运行配置
# ════════════════════════════════════════════════════════════════════
class VisionRuntimeConfig:
    """像素闭环运行配置"""
    EXPECTED_WIDTH = 640                 # 运行期望画面宽度
    EXPECTED_HEIGHT = 480                # 运行期望画面高度
    CENTER_X = 320                       # 下位机像素中心X
    CENTER_Y = 240                       # 下位机像素中心Y
    DEBUG_OVERLAY = True                 # Web画面调试叠加层
    MAX_COORD_JUMP = 120                 # 单帧最大允许坐标跳变(像素)
    TARGET_LOST_RESET_FRAMES = 10        # 连续丢目标后重置滤波
    INITIAL_STABLE_FRAMES = 3            # 模式切换/重置后首发前所需稳定帧数
    INITIAL_STABLE_TOLERANCE = 40        # 连续稳定帧允许的最大坐标差(像素)
    Z_DEADZONE = 2                       # z像素差死区
    Z_LIMIT = 200                        # z像素差限幅
    LOG_BOOT_EVENTS = True               # 是否记录启动阶段耗时日志
    BOOT_LOG_DIR = "logs"                # 启动日志目录


# ════════════════════════════════════════════════════════════════════
# 颜色HSV阈值配置
# ════════════════════════════════════════════════════════════════════
class ColorHSV:
    """颜色HSV阈值配置（可在此处调整）"""
    
    # 红色需要两个范围（HSV空间中红色跨越0°和360°）
    red = {
        'Lower1': [155, 30, 30],   # HSV下界1
        'Upper1': [180, 255, 255], # HSV上界1
        'Lower2': [0, 30, 30],     # HSV下界2
        'Upper2': [15, 255, 255],  # HSV上界2
    }
    
    green = {
        'Lower': [35, 30, 30],
        'Upper': [80, 255, 255],
    }
    
    blue = {
        'Lower': [100, 50, 50],
        'Upper': [125, 255, 255],
    }


# ════════════════════════════════════════════════════════════════════=
# 颜色编码配置
# ════════════════════════════════════════════════════════════════════
class ColorCode:
    """颜色编码映射"""
    RED = 1
    GREEN = 2
    BLUE = 3
    
    # 名称到编码的映射
    NAME_TO_CODE = {
        'red': 1,
        'green': 2,
        'blue': 3,
    }
    
    # 编码到名称的映射
    CODE_TO_NAME = {
        1: 'red',
        2: 'green',
        3: 'blue',
    }
    
    # 待检测的颜色列表
    DETECT_ORDER = ['red', 'green', 'blue']


# ════════════════════════════════════════════════════════════════════
# 目标检测参数
# ════════════════════════════════════════════════════════════════════
class DetectParams:
    """目标检测参数"""
    
    # 实心球检测
    SOLID_MIN_AREA = 500         # 最小轮廓面积
    SOLID_CIRCULARITY = 0.75     # 最小圆形度
    
    # 圆环检测
    RING_MIN_AREA = 500          # 最小轮廓面积
    RING_MIN_INNER_AREA = 200    # 最小内环面积
    RING_CIRCULARITY = 0.65      # 最小圆形度
    RING_INNER_CIRCULARITY = 0.6 # 内环最小圆形度
    RING_MIN_WIDTH = 5           # 最小环宽
    RING_MAX_WIDTH = 50          # 最大环宽
    
    # 稳定性验证
    STABILITY_FRAMES = 5         # 验证帧数
    STABILITY_THRESHOLD = 5      # 坐标变化阈值（像素）


# ════════════════════════════════════════════════════════════════════
# 协议配置
# ════════════════════════════════════════════════════════════════════
class ProtocolConfig:
    """通信协议配置"""
    FRAME_HEADER = 0x66          # 帧头
    FRAME_TAIL = 0x77            # 帧尾
    
    # 任务码定义
    TASK_IDLE = 0x00             # 空闲
    TASK_TRAY = 0x01             # 识别物料盘
    TASK_BLOCK = 0x02            # 识别物料
    TASK_RGB = 0x03              # 色环定位
    TASK_STACK = 0x04            # 码垛定位
    TASK_FINAL_TRAY = 0x05       # 决赛物料盘
    TASK_FINAL_PLACE = 0x06      # 决赛放置
    TASK_GRAB = 0x07             # 请求抓取
    TASK_FINAL_CALIB = 0x08      # 决赛抓取校准
    
    # 接收数据长度（无预留位版本,检验位和帧尾分开的）
    RECV_LEN = {
        0x01: 8,   # 物料盘
        0x02: 9,   # 物料识别
        0x03: 10,   # 色环定位
        0x04: 10,   # 码垛定位
        0x05: 8,   # 决赛物料盘
        0x06: 6,   # 决赛放置
        0x07: 6,   # 请求抓取
        0x08: 11,  # 决赛抓取校准
    }


# ════════════════════════════════════════════════════════════════════
# 窗口配置
# ════════════════════════════════════════════════════════════════════
class WindowConfig:
    """窗口显示配置"""
    MAIN_WINDOW = "Detection Preview"  # 主窗口名称
    WINDOW_FLAGS = cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_EXPANDED


# ════════════════════════════════════════════════════════════════════
# 测试配置
# ════════════════════════════════════════════════════════════════════
class TestConfig:
    """测试相关配置"""
    HEARTBEAT_INTERVAL = 2.0      # 心跳间隔（秒）
    RETRY_COUNT = 3               # 重试次数
    RETRY_DELAY = 0.5             # 重试间隔（秒）
    DATA_COUNT = 10               # 批量发送次数
    CYCLE_COUNT = 20              # 循环测试次数




# 将配置转换为OpenCV和NumPy格式
COLOR_HSV = {
    'red': {
        'Lower1': np.array([155, 30, 30]),
        'Upper1': np.array([180, 255, 255]),
        'Lower2': np.array([0, 30, 30]),
        'Upper2': np.array([15, 255, 255]),
    },
    'green': {
        'Lower': np.array([35, 30, 30]),
        'Upper': np.array([80, 255, 255]),
    },
    'blue': {
        'Lower': np.array([100, 50, 50]),
        'Upper': np.array([125, 255, 255]),
    },
}

COLOR_CODE_MAP = {'red': 1, 'green': 2, 'blue': 3}
COLOR_LIST = ['red', 'green', 'blue']
