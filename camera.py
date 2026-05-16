#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
视频流采集模块
==============

使用多线程方式采集摄像头帧，提高采集效率
"""

import cv2
import threading
import time
import numpy as np
from typing import Optional, Tuple


class VideoStream:
    """
    多线程视频流采集类
    
    特点：
    - 使用独立线程持续读取帧
    - 始终获取最新帧，不积压
    - 支持暂停/恢复功能
    """
    
    def __init__(self, camera_id: int = 0, width: int = 640, height: int = 480, 
                 fps: int = 20, buffer_size: int = 2, fourcc: str = "MJPG"):
        """
        初始化视频流
        
        Args:
            camera_id: 摄像头ID（默认0）
            width: 画面宽度
            height: 画面高度
            fps: 目标帧率
            buffer_size: 缓冲区大小
            fourcc: 视频编码格式
        """
        self.camera_id = camera_id
        self.width = width
        self.height = height
        self.fps = fps
        self.buffer_size = buffer_size
        self.fourcc = fourcc
        
        # 视频流属性
        self.cap: Optional[cv2.VideoCapture] = None
        self.frame: Optional[np.ndarray] = None
        self.grabbed: bool = False
        
        # 线程控制
        self.running = False
        self.thread: Optional[threading.Thread] = None
        self.lock = threading.Lock()
        
        # 性能统计
        self.fps_calc = 0
        self.frame_count = 0
        self.start_time = 0
        
        # 暂停控制
        self.paused = False
        self.pause_lock = threading.Lock()
    
    def start(self) -> bool:
        """
        启动视频流
        
        Returns:
            bool: 启动是否成功
        """
        try:
            # 打开摄像头
            self.cap = cv2.VideoCapture(self.camera_id, cv2.CAP_V4L2)
            
            if not self.cap.isOpened():
                print(f"[Camera] Error: Cannot open camera {self.camera_id}")
                return False
            
            # 设置摄像头参数
            if self.fourcc:
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.cap.set(cv2.CAP_PROP_FPS, self.fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, self.buffer_size)
            
            # 读取第一帧确认正常
            success, frame = self.cap.read()
            if not success or frame is None:
                print("[Camera] Error: Cannot read first frame")
                return False
            
            self.frame = frame
            
            # 启动采集线程
            self.start_time = time.time()
            self.running = True
            self.thread = threading.Thread(target=self._capture_loop, daemon=True)
            self.thread.start()

            print(
                f"[Camera] Started: {self.width}x{self.height} @ "
                f"{self.fps}fps, fourcc={self.fourcc}, buffer={self.buffer_size}"
            )
            return True
            
        except Exception as e:
            print(f"[Camera] Error starting: {e}")
            return False
    
    def _capture_loop(self):
        """采集循环（内部方法）"""
        while self.running:
            try:
                # 检查暂停状态
                with self.pause_lock:
                    if self.paused:
                        time.sleep(0.01)
                        continue
                
                # 读取帧
                if self.cap is not None and self.cap.isOpened():
                    success = self.cap.grab()
                    if success:
                        # 只保留最新帧
                        with self.lock:
                            self.grabbed = True
                            # 实际读取解码
                            ret, frame = self.cap.retrieve()
                            if ret:
                                self.frame = frame
                        
                        # 统计FPS
                        self.frame_count += 1
                        elapsed = time.time() - self.start_time
                        if elapsed >= 1.0:
                            self.fps_calc = self.frame_count / elapsed
                            self.frame_count = 0
                            self.start_time = time.time()
                
            except Exception as e:
                print(f"[Camera] Capture error: {e}")
                break
    
    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        """
        读取当前帧
        
        Returns:
            tuple: (是否成功, 帧图像)
        """
        with self.lock:
            if self.frame is not None:
                return True, self.frame.copy()
            return False, None
    
    def get_fps(self) -> float:
        """
        获取当前帧率
        
        Returns:
            float: 帧率
        """
        return self.fps_calc
    
    def pause(self):
        """暂停采集"""
        with self.pause_lock:
            self.paused = True
    
    def resume(self):
        """恢复采集"""
        with self.pause_lock:
            self.paused = False
    
    def stop(self):
        """停止视频流"""
        self.running = False
        
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        
        if self.cap is not None:
            self.cap.release()
        
        print("[Camera] Stopped")
    
    def is_opened(self) -> bool:
        """检查摄像头是否打开"""
        return self.cap is not None and self.cap.isOpened()


class CameraPreview:
    """
    摄像头预览窗口类
    
    方便调试时显示画面
    """
    
    def __init__(self, window_name: str = "Camera Preview"):
        self.window_name = window_name
        self.enabled = True
        
        # 创建窗口
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    
    def show(self, frame: np.ndarray):
        """显示帧"""
        if self.enabled and frame is not None:
            cv2.imshow(self.window_name, frame)
    
    def wait_key(self, delay: int = 1) -> int:
        """等待按键"""
        return cv2.waitKey(delay) & 0xFF
    
    def destroy(self):
        """销毁窗口"""
        cv2.destroyWindow(self.window_name)
    
    def toggle(self):
        """切换显示开关"""
        self.enabled = not self.enabled
        return self.enabled
