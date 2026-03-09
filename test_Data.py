# 2025年工创赛智能物流搬运赛道--西安理工大学塔吊结构--视觉部分开源
# 时间：2025/8/14 版本号：1.0

#这里是一些要下的库，大部分直接pip就能下下来
import cv2
#import matplotlib as plt
import numpy as np
import serial as ser
import serial
import threading
import serial.tools.list_ports
#from pyzbar.pyzbar import decode

# ====== 测试模式开关 ======
TEST_MODE = True   # 没有串口设备时设为 True，有真实串口时设为 False

class DummySerial:
    """模拟串口：write 打印数据，read 返回空"""
    def write(self, data: bytes):
        print("[DummySerial 写出]:", list(data))
        return len(data)

    def read(self, size: int = 1):
        # 模拟“当前没有新数据”
        return b""

# 从这里开始到93行都是卡尔曼滤波算法的初始化步骤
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

# 初始化变量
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

    # 更新测量值
    kalman.correct(measured_value)

    # 预测下一个状态
    current_prediction = kalman.predict()

    return current_prediction


def kalman_filter_2(measured_value):
    global kalman_2, last_measurement_2, current_measurement_2, last_prediction_2, current_prediction_2

    last_measurement_2 = current_measurement_2
    last_prediction_2 = current_prediction_2

    # 更新测量值
    kalman_2.correct(measured_value)

    # 预测下一个状态
    current_prediction_2 = kalman_2.predict()

    return current_prediction_2


def kalman_filter_3(measured_value):
    global kalman_3, last_measurement_3, current_measurement_3, last_prediction_3, current_prediction_3

    last_measurement_3 = current_measurement_3
    last_prediction_3 = current_prediction_3

    # 更新测量值
    kalman_3.correct(measured_value)

    # 预测下一个状态
    current_prediction_3 = kalman_3.predict()

    return current_prediction_3

# 定义串口接收和串口发送数组以及标志码unit任务码unit_target
receive = [0, 0, 0, 0]
send = [0x66, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
unit = 0
unit_target = 1

fps = 0

# 辅助函数：16位数拆分为高低字节（大端）
def u16_be(v):
    v = int(v) & 0xFFFF
    return (v >> 8) & 0xFF, v & 0xFF


def i16_be(v):
    """有符号16位转为补码高低字节"""
    v = int(v) & 0xFFFF
    return (v >> 8) & 0xFF, v & 0xFF


def build_packet(task, payload):
    """
    按新协议打包：帧头(0x66) + 任务码 + payload + 校验和 + 帧尾(0x77)
    校验范围：任务码到payload结束
    """
    packet = [0x66, int(task) & 0xFF]
    packet.extend(int(b) & 0xFF for b in payload)
    checksum = sum(packet[1:]) & 0xFF
    packet.append(checksum)
    packet.append(0x77)
    return bytearray(packet)


# 创建串口进程函数
def uart_process():
    global receive  # receive the MCU's uart
    global number
    global unit  # mean the scenario of the map
    global unit_target  # mean the target of the scenario
    k = 0

    while True:
        input = ser.read(4)
        com_input = list(input)
        if com_input:  # 如果读取结果非空，则输出
            print(com_input)
            try:
                receive[0] = int(com_input[0])
                receive[1] = int(com_input[1])
                receive[2] = int(com_input[2])
                receive[3] = int(com_input[3])
            except:
                receive = [0, 0, 0, 0]
            print(receive)
            if len(com_input) != 4:
                continue

            header, task, param, checksum = com_input[0], com_input[1], com_input[2], com_input[3]
            if header != 0x66:
                continue

            calc = (task + param) & 0xFF
            if checksum != calc:
                # 校验失败：丢包（可选：打印一次，但别刷屏）
                continue

            unit = task
            unit_target = param

if TEST_MODE:
    # 纯软件测试：不打开真实串口，不启动接收线程
    ser = DummySerial()
    print(">>> 串口测试模式：使用 DummySerial，不打开真实 /dev/ttyAMA10")
else:
    try:
        ser = serial.Serial(port="/dev/ttyAMA10", baudrate=115200, timeout=0.05)
        # ser = serial.Serial(port="COM7", baudrate=115200, timeout=0.05)
        serial_thread = threading.Thread(target=uart_process)
        serial_thread.daemon = True
        serial_thread.start()
        print(">>> 串口已打开，正常模式运行")
    except Exception as e:
        print(">>> 串口打开失败，自动退回测试模式：", e)
        ser = DummySerial()
        TEST_MODE = True

def color_blocks_position_WL (img,color,size_code):
    """
    根据命令借助HSV颜色阈值筛选识别指定的物料
    :param img: 输入的图像
    :param color: 要追踪的颜色目标对象（RGB）
    :param size_code: 颜色色块面积限幅（用于灵活筛选追踪颜色大小）
    :return: 相应色块的中心坐标
    """
    # 定义颜色识别阈值（HSV）
    color_dist = {'red': {'Lower1': np.array([156, 60, 60]), 'Upper1': np.array([180, 255, 255]),'Lower2': np.array([0, 60, 60]), 'Upper2': np.array([6, 255, 255])},
              'blue': {'Lower': np.array([100, 100, 45]), 'Upper': np.array([124, 255, 255])},
              'green': {'Lower': np.array([38, 80, 45]), 'Upper': np.array([90, 255, 255])},
              }
    ball_color = color
    if img is not None:
        gs_img = cv2.GaussianBlur(img, (5, 5), 0)                     # 高斯模糊
        hsv_img = cv2.cvtColor(gs_img, cv2.COLOR_BGR2HSV)                 # 转化成HSV图像
        erode_hsv = cv2.erode(hsv_img, None, iterations=2)                   # 腐蚀 粗的变细（平整边缘）
        inRange_hsv = None
        # 红色在HSV空间阈值有两部分所以需要特殊处理
        if (ball_color == 'red'):
            inRange_hsv1 = cv2.inRange(erode_hsv, color_dist[ball_color]['Lower1'], color_dist[ball_color]['Upper1'])
            res1 = cv2.bitwise_and(erode_hsv, erode_hsv, mask=inRange_hsv1)
            inRange_hsv2 = cv2.inRange(erode_hsv, color_dist[ball_color]['Lower2'], color_dist[ball_color]['Upper2'])
            res2 = cv2.bitwise_and(erode_hsv, erode_hsv, mask=inRange_hsv2)
            inRange_hsv = inRange_hsv1 + inRange_hsv2
        else:
            inRange_hsv = cv2.inRange(erode_hsv, color_dist[ball_color]['Lower'], color_dist[ball_color]['Upper'])
        cv2.imshow("end2",erode_hsv)
        cv2.imshow("end",inRange_hsv)
        cnts = cv2.findContours(inRange_hsv.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]# 找角点
        c = max(cnts, key=cv2.contourArea)# 筛选面积最大的色块
        size = int(cv2.contourArea(c))
        print(size)
        if (size > size_code): # 面积限幅
            rect = cv2.minAreaRect(c)
            box = cv2.boxPoints(rect)
            # 临时注释掉绘图，防止崩溃
            # cv2.drawContours(img0, [np.int0(box)], -1, (0, 255, 255), 2)
            center_x, center_y = rect[0]
            return (int(center_x), int(center_y)) # 返回相应色块的中心坐标
        else:
            pass
    else:
        print("无画面")


def color_circle_position(img):
    """
    色环识别辅助实现定位
    :param img: 输入的图像
    :return: 三个色环的中心坐标 x1,y1,x2,y2,x3,y3
    """
    erode_hsv = cv2.erode(img, None, iterations=2)  # 腐蚀 粗的变细
    kernel = np.ones((7, 7), np.uint8)  # 5,5
    diRange_hsv = cv2.dilate(erode_hsv, kernel, 1)  # 膨胀 填补空洞
    gray_img = cv2.cvtColor(diRange_hsv, cv2.COLOR_BGR2GRAY)  # 转化为单通道灰度图

    # 限制对比度自适应直方图均衡，非常好的增强对光线鲁棒性的方法，但是阈值过大容易出现噪点
    clahe = cv2.createCLAHE(clipLimit=5.0, tileGridSize=(8, 8))  # 5.0
    clahed = clahe.apply(gray_img)  # 对灰度图做 CLAHE 均衡

    # 计算形态学梯度（增强物体边缘）
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    gradient = cv2.morphologyEx(gray_img, cv2.MORPH_GRADIENT, kernel)

    result = cv2.GaussianBlur(gradient, (7, 7), 3, 3)  # 高斯模糊 平滑边缘

    eqal_img = cv2.convertScaleAbs(result, alpha=4, beta=0)  # 再整体增强对比度
    cv2.imshow("video2", eqal_img)
    eqal_img = cv2.GaussianBlur(eqal_img, (7, 7), 3, 3)  # 再一次高斯模糊 平滑边缘

    retval, threshold_img = cv2.threshold(eqal_img, 70, 255, cv2.THRESH_BINARY)  # 二值化

    threshold_img = cv2.GaussianBlur(threshold_img, (9, 9), 3, 3)  # 最后再来一次高斯模糊 平滑边缘

    # canny_img = cv2.Canny(gradient,120,200)

    # diRange_img = cv2.dilate(canny_img, kernel, 1)

    # 霍夫圆检测
    circles = cv2.HoughCircles(threshold_img, cv2.HOUGH_GRADIENT_ALT, 1.5, 50, param1=100, param2=0.95, minRadius=15,
                               maxRadius=50)
    cv2.imshow("video", gray_img)

    cv2.imshow("video3", threshold_img)

    try:
        if (len(circles[0]) == 3):
            circles = np.uint16(np.around(circles))
            # 遍历
            for circle in circles[0, :]:
                cv2.circle(img, (circle[0], circle[1]), circle[2], (0, 0, 255), 2)
                cv2.circle(img, (circle[0], circle[1]), 2, (255, 0, 0), 2)
            circle_all = [circles[0][0], circles[0][1], circles[0][2]]
            circle_list = sorted(circle_all, key=lambda x: x[0])
            return (circle_list[0][0], circle_list[0][1], circle_list[1][0], circle_list[1][1], circle_list[2][0],
                    circle_list[2][1])  # 依次返回色环的中心坐标
    except:
        pass


def Judgeposition(qx1, qx2, qx3):
    """
    决赛时在粗加工区识别三种颜色物料并按照X坐标大小排序
    :param qx1 qx2 qx3:输入识别到的三种颜色物料坐标
    :return: 按照X排序的索引
    """
    sorted_indices = sorted([0, 1, 2], key=lambda i: [qx1, qx2, qx3][i])  # 利用sorted根据索引x值进行排序索引值
    return sorted_indices

def Judgeorder(qx1, qx2, qx3):
    """
    决赛时在粗加工区根据排序后的索引确定从左到右的颜色顺序
    :param qx1 qx2 qx3:输入识别到的三种颜色物料坐标
    :return: 颜色顺序码
    """
    sorted_indices = Judgeposition(qx1, qx2, qx3)
    # 根据排序后的索引确定颜色顺序
    if sorted_indices == [2, 1, 0]:  # qx1 < qx2 < qx3
        return 0x01  # RGB
    elif sorted_indices == [2, 0, 1]:  # qx1 < qx3 < qx2
        return 0x02  # RBG
    elif sorted_indices == [1, 2, 0]:  # qx2 < qx1 < qx3
        return 0x03  # GRB
    elif sorted_indices == [1, 0, 2]:  # qx2 < qx3 < qx1
        return 0x04  # GBR
    elif sorted_indices == [0, 2, 1]:  # qx3 < qx1 < qx2
        return 0x05  # BRG
    elif sorted_indices == [0, 1, 2]:  # qx3 < qx2 < qx1
        return 0x06  # BGR


def display(img, bbox):
    """
    在图像上绘制二维码的边界框和中心点
    :param img: 输入图像
    :param bbox: 边界框坐标
    """
    if bbox is None:
        print("边界框为空，无法绘制")
        return

    # 将边界框坐标转换为整数类型
    bbox = bbox.astype(int)
    # 打印边界框坐标
    print("Boundary Box Coordinates:", bbox)

    # 确保 bbox 的形状是 (4, 2)
    if len(bbox) == 1:
        bbox = bbox[0]

    # 绘制边界框
    n = len(bbox)
    for j in range(n):
        pt1 = tuple(bbox[j])
        pt2 = tuple(bbox[(j + 1) % n])
        cv2.line(img, pt1, pt2, (255, 0, 0), 3)

    # 计算边界框的中心点
    center_x = int(np.mean(bbox[:, 0]))
    center_y = int(np.mean(bbox[:, 1]))

    # 绘制中心点
    cv2.circle(img, (center_x, center_y), 5, (0, 255, 0), -1)

if __name__ == "__main__":
    # 强制指定使用 V4L2 后端，这是 Linux 上最原始、最稳定的驱动
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2) 
    
    # 加上下面这一句，强制使用 MJPG 格式！！！
    #cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))

    # 最好再显式设置一下分辨率和帧率，防止驱动瞎猜
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)
    
    loop_counter = 0
    while True:
        success, img0 = cap.read()

        if success:
            loop_counter += 1 # 每一帧计数加1
            
            # ---------------------------------------------------------
            # 新增：空闲状态处理 (Unit = 0)
            # ---------------------------------------------------------
            if unit == 0:
                # 为了防止刷屏，我们要“限流”
                # 假设帧率是30fps， % 30 意味着每30帧（约1秒）打印一次
                if loop_counter % 40 == 0:
                    print(f">>> [系统正常] 当前空闲 (Unit=0) | 等待电控指令... | 计数: {loop_counter}")
                    
            # ---------------------------------------------------------
            # 原有的状态打印 (Unit != 0)
            # ---------------------------------------------------------
            else:
                # 有任务时，我们也稍微限流一下，或者每一帧都打（取决于你想看多细）
                # 这里设置为每 10 帧打一次，方便看清数据
                if loop_counter % 20 == 0:
                    state_name = {
                        1: "【状态 1】识别物料盘",
                        2: "【状态 2】识别指定颜色物料",
                        3: "【状态 3】色环定位",
                        4: "【状态 4】码垛定位",
                        5: "【状态 5】决赛物料盘定位",
                        8: "【状态 8】决赛抓取校准"
                    }.get(unit, f"【未知状态 {unit}】")
                    
                    print(f"\n{'='*40}")
                    print(f"{state_name}")
                    print(f"指令参数 unit_target={unit_target}")
                    print('='*40)

            if (unit == 1):
                # 物料盘识别定位返回三色块中心坐标
                print(">>> 正在识别物料盘...")
                try:
                    poz_x1, poz_y1 = color_blocks_position_WL(img0, 'red', 2000)
                    poz_x2, poz_y2 = color_blocks_position_WL(img0, 'green', 2000)
                    poz_x3, poz_y3 = color_blocks_position_WL(img0, 'blue', 2000)
                    poz_x0 = int((poz_x1 + poz_x2 + poz_x3) / 3)
                    poz_y0 = int((poz_y1 + poz_y2 + poz_y3) / 3)
                    measured_x = poz_x0
                    measured_y = poz_y0
                    z = np.array([[measured_x], [measured_y]], dtype=np.float32)
                    x = kalman_filter(z)
                    qx0 = int(x[0][0])
                    qy0 = int(x[1][0])
                    
                    # 按协议：task=0x01，payload=[xH,xL,yH,yL]
                    xH, xL = u16_be(qx0)
                    yH, yL = u16_be(qy0)
                    FH = build_packet(0x01, [xH, xL, yH, yL])
                    write_len = ser.write(FH)
                    print(list(FH))
                except:
                    pass

            elif (unit == 2):
                # 按照串口接收的任务码通过颜色筛选相应的物料，返回物料中心坐标
                color_name = {1: "红色", 2: "绿色", 3: "蓝色"}.get(unit_target, "未知")
                print(f">>> 正在识别 {color_name} 物料...")
                try:
                    if (unit_target == 1):
                        print(f">>> 调用颜色识别函数...")
                        poz_x0, poz_y0 = color_blocks_position_WL(img0, 'red', 4000)
                        print(f"识别返回坐标: {poz_x0}, {poz_y0}")
                        if poz_x0 is None or poz_y0 is None:
                            print(f">>> 识别失败，坐标为空")
                            pass
                        else:
                            print(f">>> 识别成功，坐标为: {poz_x0}, {poz_y0}")
                        send[2] = 0x01
                        print(f">>> 红色物料识别成功...")
                    elif (unit_target == 2):
                        poz_x0, poz_y0 = color_blocks_position_WL(img0, 'green', 4000)
                        send[2] = 0x02
                    elif (unit_target == 3):
                        poz_x0, poz_y0 = color_blocks_position_WL(img0, 'blue', 4000)
                        send[2] = 0x03
                    else:
                        pass
                    measured_x = poz_x0
                    measured_y = poz_y0
                    z = np.array([[measured_x], [measured_y]], dtype=np.float32)
                    x = kalman_filter(z)
                    qx0 = int(x[0][0])
                    qy0 = int(x[1][0])

                    # 颜色编码已经写在 send[2] 中：1/2/3
                    color = int(send[2]) & 0xFF
                    xH, xL = u16_be(qx0)
                    yH, yL = u16_be(qy0)
                    # 按协议：task=0x02，payload=[color,xH,xL,yH,yL]
                    FH = build_packet(0x02, [color, xH, xL, yH, yL])
                    write_len = ser.write(FH)
                    print(list(FH))
                except:
                    pass

            elif (unit == 3):
                # 色环定位：识别三个色环返回中心色环中心以及左右色环Y差值做定位
                print(">>> 正在进行色环定位...")
                try:
                    poz_x1, poz_y1, poz_x2, poz_y2, poz_x3, poz_y3 = color_circle_position(img0)
                    measured_x1 = poz_x1
                    measured_y1 = poz_y1

                    measured_x2 = poz_x2
                    measured_y2 = poz_y2

                    measured_x3 = poz_x3
                    measured_y3 = poz_y3

                    z1 = np.array([[measured_x1], [measured_y1]], dtype=np.float32)
                    x1 = kalman_filter(z1)
                    qx1 = int(x1[0][0])
                    qy1 = int(x1[1][0])

                    z2 = np.array([[measured_x2], [measured_y2]], dtype=np.float32)
                    x2 = kalman_filter_2(z2)
                    qx2 = int(x2[0][0])
                    qy2 = int(x2[1][0])

                    z3 = np.array([[measured_x3], [measured_y3]], dtype=np.float32)
                    x3 = kalman_filter_3(z3)
                    qx3 = int(x3[0][0])
                    qy3 = int(x3[1][0])

                    # 中心环坐标和左右环Y差
                    y_diff = qy1 - qy3
                    xH, xL = u16_be(qx2)
                    yH, yL = u16_be(qy2)
                    zH, zL = i16_be(y_diff)
                    # 按协议：task=0x03，payload=[xH,xL,yH,yL,zH,zL]
                    FH = build_packet(0x03, [xH, xL, yH, yL, zH, zL])
                    print(y_diff)
                    write_len = ser.write(FH)
                    print(list(FH))
                except:
                    pass

            elif (unit == 4):
                # 第二轮暂存区码垛时借助物料做位置校准
                print(">>> 正在进行码垛定位...")
                try:
                    poz_x1, poz_y1 = color_blocks_position_WL(img0, 'blue', 3000)
                    poz_x2, poz_y2 = color_blocks_position_WL(img0, 'green', 3000)
                    poz_x3, poz_y3 = color_blocks_position_WL(img0, 'red', 3000)

                    measured_x1 = poz_x1
                    measured_y1 = poz_y1

                    measured_x2 = poz_x2
                    measured_y2 = poz_y2

                    measured_x3 = poz_x3
                    measured_y3 = poz_y3

                    z1 = np.array([[measured_x1], [measured_y1]], dtype=np.float32)
                    x1 = kalman_filter(z1)
                    qx1 = int(x1[0][0])
                    qy1 = int(x1[1][0])

                    z2 = np.array([[measured_x2], [measured_y2]], dtype=np.float32)
                    x2 = kalman_filter_2(z2)
                    qx2 = int(x2[0][0])
                    qy2 = int(x2[1][0])

                    z3 = np.array([[measured_x3], [measured_y3]], dtype=np.float32)
                    x3 = kalman_filter_3(z3)
                    qx3 = int(x3[0][0])
                    qy3 = int(x3[1][0])
                    
                    y_diff = qy1 - qy3
                    xH, xL = u16_be(qx2)
                    yH, yL = u16_be(qy2)
                    zH, zL = i16_be(y_diff)
                    # 按协议：task=0x04，payload=[xH,xL,yH,yL,zH,zL]
                    FH = build_packet(0x04, [xH, xL, yH, yL, zH, zL])
                    print(qx2, qy2)
                    print(y_diff)
                    write_len = ser.write(FH)
                    print(list(FH))

                except:
                    pass

            elif (unit == 5):
                # 决赛物料盘定位，这里直接使用圆环识别定位中心（可选）
                print(">>> 正在进行决赛物料盘定位...")
                try:
                    poz_x1, poz_y1, poz_x2, poz_y2, poz_x3, poz_y3 = color_circle_position(img0)
                    poz_x0 = int((poz_x1 + poz_x2 + poz_x3) / 3)
                    poz_y0 = int((poz_y1 + poz_y2 + poz_y3) / 3)
                    measured_x = poz_x0
                    measured_y = poz_y0
                    z = np.array([[measured_x], [measured_y]], dtype=np.float32)
                    x = kalman_filter(z)
                    qx0 = int(x[0][0])
                    qy0 = int(x[1][0])

                    xH, xL = u16_be(qx0)
                    yH, yL = u16_be(qy0)
                    # 按协议：task=0x05，payload=[xH,xL,yH,yL]
                    FH = build_packet(0x05, [xH, xL, yH, yL])
                    write_len = ser.write(FH)
                    print(list(FH))
                except:
                    pass

            elif (unit == 8):
                # 决赛按从左到右颜色顺序识别抓取，在粗加工区识别三个地上的物料返回物料颜色顺序发送给下位机直接抓取
                print(">>> 正在进行决赛抓取校准...")
                try:
                    poz_x1, poz_y1 = color_blocks_position_WL(img0, 'blue',2000)
                    poz_x2, poz_y2 = color_blocks_position_WL(img0, 'green',2000)
                    poz_x3, poz_y3 = color_blocks_position_WL(img0, 'red',2000)

                    measured_x1 = poz_x1
                    measured_y1 = poz_y1

                    measured_x2 = poz_x2
                    measured_y2 = poz_y2

                    measured_x3 = poz_x3
                    measured_y3 = poz_y3

                    z1 = np.array([[measured_x1], [measured_y1]], dtype=np.float32)
                    x1 = kalman_filter(z1)  # 卡尔曼
                    qx1 = int(x1[0][0])
                    qy1 = int(x1[1][0])

                    z2 = np.array([[measured_x2], [measured_y2]], dtype=np.float32)
                    x2 = kalman_filter_2(z2)
                    qx2 = int(x2[0][0])
                    qy2 = int(x2[1][0])

                    z3 = np.array([[measured_x3], [measured_y3]], dtype=np.float32)
                    x3 = kalman_filter_3(z3)
                    qx3 = int(x3[0][0])
                    qy3 = int(x3[1][0])

                    sorted_indices = Judgeposition(qx1, qx2, qx3)  # 获取排序后的索引
                    order = Judgeorder(qx1, qx2, qx3)  # 获取颜色顺序码
                    print(qx1, qx2, qx3)#BGR顺序
                    print(order)

                    # 根据排序后的索引获取中间位置的 y 坐标
                    middle_y = [qy1, qy2, qy3][sorted_indices[1]]
                    middle_x = [qx1, qx2, qx3][sorted_indices[1]]

                    # 计算左边减去右边的 y 差值
                    left_y = [qy1, qy2, qy3][sorted_indices[0]]
                    right_y = [qy1, qy2, qy3][sorted_indices[2]]
                    y_diff = left_y - right_y

                    xH, xL = u16_be(middle_x)
                    yH, yL = u16_be(middle_y)
                    zH, zL = i16_be(y_diff)
                    order_val = int(order) & 0xFF
                    # 按协议：task=0x08，payload=[xH,xL,yH,yL,zH,zL,order]
                    FH = build_packet(0x08, [xH, xL, yH, yL, zH, zL, order_val])
                    write_len = ser.write(FH)
                    print(qx1, qx2, qx3)  # BGR顺序
                    print(order)
                    print(list(FH))
                    fps = fps + 1
                    #print(fps)

                except:
                    pass
          
            # elif (unit == 9):
            #     # OpenCV二维码检测器
            #     qrDecoder = cv2.QRCodeDetector()

            #     # 打开二号摄像头
            #     cap2 = cv2.VideoCapture(2)
            #     if not cap2.isOpened():
            #         print("无法打开摄像头")

            #     else:
            #         try:
            #             # 从摄像头读取一帧图像
            #             success, img0 = cap2.read()
            #             if not success:
            #                 print("无法读取摄像头图像")
            #                 continue

            #             # 检测并解码二维码
            #             # 使用 detectAndDecode 方法，它会返回三个值：数据、边界框和矫正后的图像
            #             # 但我们只需要前两个
            #             data, bbox, _ = qrDecoder.detectAndDecode(img0)

            #             # 复制原始图像用于绘制
            #             # display_img = img0.copy()

            #             if data and bbox is not None:
            #                 print(f"检测到二维码: 数据 = '{data}'")

            #                 # 在画面上绘制边界框和中心点
            #                 display(img0, bbox)
            #                 cv2.imshow("Results", img0)

            #                 send[1] = 0x09
                            
            #                 send[2] = int(data[0])
            #                 send[3] = int(data[1])
            #                 send[4] = int(data[2])
            #                 send[5] = int(data[4])
            #                 send[6] = int(data[5])
            #                 send[7] = int(data[6])
            #                 send[8] = 0x77
            #                 print(send)
            #                 FH = bytearray(send)
            #                 write_len = ser.write(FH)

            #             else:
            #                 print("未检测到二维码")
            #                 cv2.imshow("Results", img0)
            #         except:
            #             print("error")
            #         cap2.release()
            #         cv2.destroyAllWindows()

            # else:
            #     # 未定义的 unit（不在 1/2/3/4/5/8/9），原本会发送 0xAA 0x03 0x77
            #     # 当前项目未使用该错误帧，避免干扰下位机，故注释掉
            #     send[1] = 0xAA
            #     send[2] = 0X03
            #     send[3] = 0x77
            #     FH = bytearray(send)
            #     write_len = ser.write(FH)
            #     print(send)
            cv2.imshow("videoo", img0)
        else:
            break
        

        m_key = cv2.waitKey(1) & 0xFF

        if TEST_MODE:
            # 按数字键 0~9 来模拟不同的 unit
            if m_key == ord('0'):
                unit, unit_target = 0, 0
                print(">>> 手动切换到空闲状态 unit=0")
            elif m_key == ord('1'):
                unit, unit_target = 1, 0
                print(">>> 手动触发：unit=1 物料盘识别")
            elif m_key == ord('2'):
                unit, unit_target = 2, 1   # 例如 1=红，2=绿，3=蓝
                print(">>> 手动触发：unit=2 指定颜色识别，unit_target=1(红色)")
            elif m_key == ord('3'):
                unit, unit_target = 3, 0
                print(">>> 手动触发：unit=3 色环定位")
            elif m_key == ord('4'):
                unit, unit_target = 4, 0
                print(">>> 手动触发：unit=4 码垛定位")
            elif m_key == ord('5'):
                unit, unit_target = 5, 0
                print(">>> 手动触发：unit=5 决赛物料盘定位")
            elif m_key == ord('8'):
                unit, unit_target = 8, 0
                print(">>> 手动触发：unit=8 决赛抓取校准")
                
        if m_key == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()
