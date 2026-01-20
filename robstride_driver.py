import struct
import time
import numpy as np
from typing import Dict, Optional

from dm_usb_adapter import DmUsbAdapter
from motor import RobStrideMotor
from constants import (
    CommunicationType, 
    MODEL_MIT_POSITION_TABLE, 
    MODEL_MIT_VELOCITY_TABLE, 
    MODEL_MIT_TORQUE_TABLE, 
    MODEL_MIT_KP_TABLE, 
    MODEL_MIT_KD_TABLE
)

class RobStrideDriver:
    def __init__(self, port: str, debug: bool = False):
        """
        初始化驱动器。
        
        :param port: 串口名称
        :param debug: 是否开启调试模式
        """
        self.adapter = DmUsbAdapter(port, debug=debug)
        self.motors: Dict[str, RobStrideMotor] = {}
        self.motors_by_id: Dict[int, RobStrideMotor] = {}
        self.host_id = 0xFF
        
    def connect(self):
        """连接到底层适配器。"""
        self.adapter.open()
        print(f"已连接到 RobStride 驱动器，端口: {self.adapter.serial.port}")
        # 设置 CAN 波特率为 1000kbps (Index 0)
        self.adapter.set_can_baudrate(0)
        
    def disconnect(self):
        """断开连接。"""
        self.adapter.close()
        print("已断开 RobStride 驱动器连接")
        
    def set_can_id(self, current_id: int, new_id: int):
        """
        设置电机 CAN ID。
        
        :param current_id: 当前电机 ID
        :param new_id: 新电机 ID
        """
        # Type 7: Set CAN ID
        # Bits 23-16: New ID (Preset ID)
        # Bits 15-8: Master ID
        # Bits 7-0: Target ID
        extra_data = (new_id << 8) | self.host_id
        self._send_command(CommunicationType.SET_CAN_ID, extra_data, current_id)
        print(f"已发送 ID 修改指令: {current_id} -> {new_id} (Master: {self.host_id})")

    def scan_motors(self, timeout: float = 0.1):
        """
        快速扫描总线上的电机 (ID 1-127)。
        
        :param timeout: 等待响应的超时时间
        :return: 发现的电机 ID 列表
        """
        found_ids = []
        print("正在快速扫描所有电机 (ID 1-127)...")
        
        # 清空缓冲区
        while self.adapter.read_can_frame():
            pass
            
        # 快速发送查询指令 (Type 2: Read Parameter, Index 0 - Firmware Version)
        # 或者发送 Type 0 (Get Device ID) 如果固件支持
        # 使用 READ_PARAMETER (Type 17) 读取 0x3005 (Master ID) 或类似存在的参数
        # 这里我们尝试发送 GET_DEVICE_ID (Type 0)，这在某些固件中是 ping
        # 如果不行，可以尝试读取参数 0 (如果存在)
        
        # 策略: 发送 Type 2 (Read Param) index 0x0000 (通常不存在但会有错误回复) 
        # 或者读取 0x3005 (Master ID)
        # 既然 scan_motors 原版用的是 GET_DEVICE_ID (0)，我们先尝试这个。
        
        for dev_id in range(1, 128):
            # 发送获取设备 ID 命令
            self._send_command(CommunicationType.GET_DEVICE_ID, self.host_id, dev_id)
            
        # 等待响应
        start_time = time.time()
        while time.time() - start_time < timeout:
            frame = self.adapter.read_can_frame()
            if frame:
                can_id, data, cmd, ide, rtr = frame
                if not ide: continue
                
                # 解析回复
                # 通信类型 0 (GET_DEVICE_ID/Status)
                comm_type = (can_id >> 24) & 0x1F
                
                if comm_type == CommunicationType.GET_DEVICE_ID: # Type 0
                    # Type 0 回复格式:
                    # Bits 23-8: Status info
                    # Bits 7-0: Motor ID
                    extra_data = (can_id >> 8) & 0xFFFF
                    motor_id = extra_data & 0xFF # Device ID
                    # 或者是 can_id & 0xFF (Driver _send_command format implies device_id is lowest 8 bits)
                    # 但接收到的帧中，sender ID 位置取决于协议。
                    # 在 DM 协议中，返回帧的 ID 结构通常也是 (Type << 24) | (Data << 8) | Sender_ID
                    # robstride_driver.process_messages 中解析: motor_id = extra_data & 0xFF (bits 15-8 ? No, extra_data is bits 23-8)
                    # Wait, process_messages line 197: extra_data = (can_id >> 8) & 0xFFFF
                    # line 204: motor_id = extra_data & 0xFF. This means motor_id is bits 15-8 of the ID?
                    # 让我们仔细检查 process_messages 的逻辑
                    
                    # process_messages:
                    # comm_type = (can_id >> 24) & 0x1F
                    # extra_data = (can_id >> 8) & 0xFFFF
                    # host_id = can_id & 0xFF  <-- This assumes bits 7-0 is destination (host) ID
                    
                    # 如果 motor_id = extra_data & 0xFF，那就是 bits 15-8 of CAN ID.
                    # 这意味着 Motor ID 在 bits 15-8.
                    # 而 Host ID 在 bits 7-0.
                    
                    # 但是 Set ID 文档说:
                    # bits 15-8: Master ID
                    # bits 7-0: Target Motor ID
                    
                    # 这似乎是相反的？
                    # 发送时: Dest ID 在 bits 7-0. Master ID 在 bits 15-8.
                    # 接收时: Dest ID (Master) 在 bits 7-0. Sender ID (Motor) 在 bits 15-8.
                    
                    # 让我们看看 process_messages 的实现
                    # motor_id = extra_data & 0xFF (bits 15-8)
                    # 是的，回复帧中 Motor ID 在 15-8.
                    
                    found_id = (can_id >> 8) & 0xFF
                    
                    if found_id not in found_ids:
                        print(f"发现电机 ID: {found_id}")
                        found_ids.append(found_id)
                        
        return sorted(found_ids)

        
    def add_motor(self, name: str, motor_id: int, model: str):
        """
        添加电机到控制列表。
        
        :param name: 电机名称
        :param motor_id: 电机 ID
        :param model: 电机型号
        """
        motor = RobStrideMotor(name, motor_id, model)
        self.motors[name] = motor
        self.motors_by_id[motor_id] = motor
        
    def _send_command(self, comm_type: int, extra_data: int, device_id: int, data: bytes = b''):
        # 构建 29 位扩展 CAN ID
        # Bits 28-24: 通信类型 (Communication Type)
        # Bits 23-8:  额外数据 (Extra Data)
        # Bits 7-0:   设备 ID (Device ID)
        can_id = (comm_type << 24) | (extra_data << 8) | device_id
        
        # 通过适配器发送
        # RobStride 使用扩展帧
        self.adapter.send_can_frame(can_id, data, extended=True)
        
    def enable(self, motor_name: str):
        """使能电机。"""
        motor = self.motors[motor_name]
        self._send_command(CommunicationType.ENABLE, self.host_id, motor.id)
        
    def disable(self, motor_name: str):
        """失能电机 (Type 4: Stop)。"""
        motor = self.motors[motor_name]
        # Data: 全 0
        data = bytes([0x00]*8)
        self._send_command(CommunicationType.DISABLE, self.host_id, motor.id, data)

    def clear_warnings(self, motor_name: str):
        """
        清除警告/故障 (Type 4: Stop Motor with Byte0=1)。
        根据文档 Type 4: Byte[0]=1 时清除故障。
        """
        motor = self.motors[motor_name]
        data = bytes([0x01] + [0x00]*7)
        self._send_command(CommunicationType.DISABLE, self.host_id, motor.id, data)
        
    def set_zero_position(self, motor_name: str):
        """设置电机当前位置为零点。"""
        motor = self.motors[motor_name]
        # Type 6: Set Zero Position
        # Data: Byte0=1
        data = bytes([0x01] + [0x00]*7)
        self._send_command(CommunicationType.SET_ZERO_POSITION, self.host_id, motor.id, data)


    def control_mit(self, motor_name: str, 
                    position: float, velocity: float, 
                    kp: float, kd: float, torque: float):
        """
        发送 MIT 控制指令。
        
        :param motor_name: 电机名称
        :param position: 期望位置 (rad)
        :param velocity: 期望速度 (rad/s)
        :param kp: 位置增益
        :param kd: 速度增益
        :param torque: 前馈力矩 (Nm)
        """
        motor = self.motors[motor_name]
        model = motor.model
        
        # 获取限制值
        p_limit = MODEL_MIT_POSITION_TABLE.get(model, 12.5)
        v_limit = MODEL_MIT_VELOCITY_TABLE.get(model, 50.0)
        t_limit = MODEL_MIT_TORQUE_TABLE.get(model, 60.0)
        kp_limit = MODEL_MIT_KP_TABLE.get(model, 500.0)
        kd_limit = MODEL_MIT_KD_TABLE.get(model, 5.0)
        
        # 限幅
        position = np.clip(position, -p_limit, p_limit)
        velocity = np.clip(velocity, -v_limit, v_limit)
        kp = np.clip(kp, 0, kp_limit)
        kd = np.clip(kd, 0, kd_limit)
        torque = np.clip(torque, -t_limit, t_limit)
        
        # 转换为 uint16
        # Position: [-L, L] -> [0, 65535]
        p_u16 = int(((position / p_limit) + 1.0) * 32767.0)
        p_u16 = np.clip(p_u16, 0, 65535)
        
        # Velocity: [-L, L] -> [0, 65535]
        v_u16 = int(((velocity / v_limit) + 1.0) * 32767.0)
        v_u16 = np.clip(v_u16, 0, 65535)
        
        # Kp: [0, L] -> [0, 65535]
        kp_u16 = int((kp / kp_limit) * 65535.0)
        kp_u16 = np.clip(kp_u16, 0, 65535)
        
        # Kd: [0, L] -> [0, 65535]
        kd_u16 = int((kd / kd_limit) * 65535.0)
        kd_u16 = np.clip(kd_u16, 0, 65535)
        
        # Torque: [-L, L] -> [0, 65535] (发送在 Extra Data 域)
        t_u16 = int(((torque / t_limit) + 1.0) * 32767.0)
        t_u16 = np.clip(t_u16, 0, 65535)
        
        # 打包数据 (大端序)
        data = struct.pack('>HHHH', p_u16, v_u16, kp_u16, kd_u16)
        
        # 发送
        self._send_command(CommunicationType.OPERATION_CONTROL, t_u16, motor.id, data)

    def process_messages(self, max_messages=10):
        """
        从 CAN 总线读取消息并更新电机状态。
        建议周期性调用此函数。
        
        :param max_messages: 单次调用最大处理消息数
        """
        count = 0
        while count < max_messages:
            frame = self.adapter.read_can_frame()
            if not frame:
                break
                
            can_id, data, cmd, ide, rtr = frame
            
            if not ide: 
                continue # 跳过标准帧
                
            # 解析扩展 ID
            comm_type = (can_id >> 24) & 0x1F
            extra_data = (can_id >> 8) & 0xFFFF
            # host_id = can_id & 0xFF (这是目标 ID，应该是我们，暂时忽略)
            
            # 反馈帧中，设备 ID 在 extra_data 中
            # extra_data bits:
            # 15-14: Mode (0-3)
            # 13: Uncalibrated
            # 12: Stall
            # ...
            # 7-0: Device ID (Sender ID)
            
            if comm_type == CommunicationType.OPERATION_STATUS:
                motor_id = extra_data & 0xFF
                if motor_id in self.motors_by_id:
                    motor = self.motors_by_id[motor_id]
                    self._parse_feedback(motor, data)
            
            count += 1

    def _parse_feedback(self, motor: RobStrideMotor, data: bytes):
        if len(data) < 8:
            return
            
        # 解包大端序数据
        p_u16, v_u16, t_i16, temp_u16 = struct.unpack('>HHHH', data)
        
        model = motor.model
        p_limit = MODEL_MIT_POSITION_TABLE.get(model, 12.5)
        v_limit = MODEL_MIT_VELOCITY_TABLE.get(model, 50.0)
        t_limit = MODEL_MIT_TORQUE_TABLE.get(model, 60.0)
        
        # 转换回浮点数
        pos = (float(p_u16) / 32767.0 - 1.0) * p_limit
        vel = (float(v_u16) / 32767.0 - 1.0) * v_limit
        torque = (float(t_i16) / 32767.0 - 1.0) * t_limit
        temp = float(temp_u16) * 0.1
        
        motor.update_state(pos, vel, torque, temp)
