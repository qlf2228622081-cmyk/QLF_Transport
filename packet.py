from config import ProtocolConfig #引用配置，获取帧头0x66和帧尾0x77

class PacketHandler: #封装帧头和帧尾
    def __init__(self) -> None:
        #初始化帧头和帧尾,并构建帧头和帧尾的二进制数据
        #避免硬编码，如果想改协议，只需要改config.py中的ProtocolConfig
        self.header = ProtocolConfig.FRAME_HEADER#0x66
        self.tail = ProtocolConfig.FRAME_TAIL#0x77
    
    def build_packet(self, task_id, payload=None):
        """
        打包数据包，包含任务码和有效载荷
        Args:
         task_id: 任务码
         payload: 有效载荷：数据列表，比如（x_high,x_low,y_high,y_low,z_high,z_low）
        Returns:
         bytearray: 打包后的数据包
        """
        # 判断payload是否为None，是为了避免后续对payload进行遍历或拼接时报错（TypeError: 'NoneType' object is not iterable）。
        # 如果用户未传递payload参数（默认为None），则初始化为空列表，表示本次数据包只有任务码没有额外数据。
        if payload is None:
            payload = []

        # 构建数据包：先添加帧头，再添加任务码，然后添加payload列表中的每个元素，最后添加帧尾
        # 先用普通列表存整数，然后再转二进制
        packet = [self.header, task_id] + payload

        # 计算校验和
        check_sum_val = sum(packet[1:]) & 0xFF

        # 追加校验和以及帧尾
        packet.append(check_sum_val)
        packet.append(self.tail)

        # 返回打包后的数据包
        # bytearray类型，方便后续添加和修改数据，方便串口进行直接发送
        return bytearray(packet)
    
    def parse_packet(self, raw_data):
        """
        【解包/校验】检查接收到的数据包是否合法
        
        Args:
            raw_data (list/bytes): 接收到的一个完整包 (假设外部已经切分好了)
                                   例如: b'\x66\x01\x00\x01\x77'
        Returns:
            dict: 包含解析结果的字典
                  {valid: True/False, task_id: int, data: list, error: str}
        """
        # 转为 list 方便通过索引访问数值
        if isinstance(raw_data, bytes):
            raw_data = list(raw_data)

        # 1. 长度检查：至少要有 头+任务+校验+尾 = 4字节
        if len(raw_data) < 4:
            return {'valid': False, 'error': 'Length too short'}

        # 2. 帧头检查
        if raw_data[0] != self.header:
            return {'valid': False, 'error': f'Header error: {raw_data[0]}'}

        # 3. 帧尾检查
        if raw_data[-1] != self.tail:
            return {'valid': False, 'error': f'Tail error: {raw_data[-1]}'}

        # 4. 校验和检查 (核心安全机制)
        # 接收到的校验位是倒数第二个字节
        received_checksum = raw_data[-2]
        
        # 我们自己算一遍：范围是 [任务码 ... 数据结束]
        # 也就是去掉开头(帧头)，去掉最后两个(校验位和帧尾)
        calc_content = raw_data[1:-2] 
        calculated_checksum = sum(calc_content) & 0xFF

        if calculated_checksum != received_checksum:
            return {
                'valid': False, 
                'error': f'Checksum fail. Recv:{received_checksum}, Calc:{calculated_checksum}'
            }

        # 5. 一切正常，提取任务码和中间的数据
        task_id = raw_data[1]
        params = raw_data[2:-2] # 提取中间的数据部分

        return {
            'valid': True,
            'task_id': task_id,
            'data': params
        }