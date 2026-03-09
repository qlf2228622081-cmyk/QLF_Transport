import serial
import time
from config import SerialConfig

class SerialInterface:
    def __init__(self):
        """初始化配置，但不立刻打开串口"""
        self.ser = None
        self.port = SerialConfig.PORT
        self.baud = SerialConfig.BAUDRATE
        self.timeout = SerialConfig.TIMEOUT
        
    def open(self):
        """
        打开串口
        Returns:
            bool: 成功返回 True，失败返回 False
        """
        try:
            # 尝试创建串口对象
            self.ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
            
            # 双重确认：对象创建了，且状态是 Open
            if self.ser.is_open:
                print(f"[Serial] Opened {self.port} successfully.")
                return True
            else:
                # 极其罕见的情况：没有报错但没打开
                print(f"[Serial] Error: Port created but not open.")
                return False
                
        except Exception as e:
            # 捕获所有错误（比如找不到串口、被占用、权限不足）
            print(f"[Serial] Failed to open port: {e}")
            return False

    def close(self):
        """
        关闭串口
        Returns:
            bool: 总是返回 True (表示现在肯定是关着的状态了)
        """
        try:
            # 只有当串口存在且打开时，才去关
            if self.ser and self.ser.is_open:
                self.ser.close()
                print("[Serial] Closed.")
            # 如果本来就没开，那也没关系，反正结果是“关了”
            return True
        except Exception as e:
            print(f"[Serial] Error closing port: {e}")
            return False

    def send_msg(self, data_bytes):
        """发送数据"""
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(data_bytes)
                return True
            except Exception as e:
                print(f"[Serial] Send error: {e}")
        return False

    def recv_msg(self):
        """非阻塞接收：有多少读多少"""
        if not self.ser or not self.ser.is_open:
            return b''

        try:
            # 检查缓冲区有多少字节
            waiting_bytes = self.ser.in_waiting 
            if waiting_bytes > 0:
                return self.ser.read(waiting_bytes)
            return b''
        except Exception as e:
            print(f"[Serial] Read error: {e}")
            return b''