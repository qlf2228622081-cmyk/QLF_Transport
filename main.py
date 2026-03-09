#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import cv2
import time
import serial
import numpy as np
import threading

# 导入你的模块
from camera import VideoStream
from config import CameraConfig, SerialConfig, ProtocolConfig, TestConfig

# 全局变量控制主循环
running = True

def main():
    global running
    
    # 1. 初始化串口
    try:
        ser = serial.Serial(
            port=SerialConfig.PORT,
            baudrate=SerialConfig.BAUDRATE,
            timeout=SerialConfig.TIMEOUT
        )
        print(f"[Main] Serial opened: {SerialConfig.PORT}")
    except Exception as e:
        print(f"[Main] Serial error: {e}")
        # 如果串口失败，视情况决定是否继续（这里选择继续调试视觉）
        ser = None

    # 2. 初始化摄像头 (使用你的 VideoStream 类)
    video = VideoStream(
        camera_id=CameraConfig.CAMERA_ID,
        width=CameraConfig.WIDTH,
        height=CameraConfig.HEIGHT,
        fps=CameraConfig.FPS
    )
    
    if not video.start():
        print("[Main] Camera failed to start!")
        return

    print("[Main] System initialized. Starting loop...")

    try:
        while running:
            # A. 读取图像
            success, frame = video.read()
            if not success:
                time.sleep(0.01)
                continue

            # ---------------------------------------------------------
            # B. 在这里写你的视觉处理逻辑
            # ---------------------------------------------------------
            # 示例：转为HSV
            # hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            # ... 你的巡线或识别代码 ...
            
            # C. 发送数据 (示例)
            # if ser and ser.is_open:
            #     data = bytearray([0x66, ... , 0x77])
            #     ser.write(data)

            # D. 显示画面 (注意：上电自启时必须关闭 imshow)
            # cv2.imshow("Debug", frame)
            # if cv2.waitKey(1) & 0xFF == ord('q'):
            #     break
            
            # 简单的帧率打印，证明程序在跑
            # print(f"FPS: {video.get_fps():.2f}")

    except KeyboardInterrupt:
        print("[Main] Stopping by user...")
    finally:
        # 清理资源
        video.stop()
        if ser:
            ser.close()
        cv2.destroyAllWindows()
        print("[Main] Stopped.")

if __name__ == "__main__":
    main()