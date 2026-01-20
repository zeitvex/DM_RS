import struct
import time
import queue
import threading
from typing import Optional, Dict, Any

from robstride_driver import RobStrideDriver
from constants import CommunicationType
from gui_utils import PARAMETER_TABLE, ParamType, get_pack_format

class GuiBackend(RobStrideDriver):
    def __init__(self, port: str, debug: bool = False):
        super().__init__(port, debug)
        self.host_id = 0xFD # 根据文档，主机 ID 默认为 0xFD
        self.parameter_values = {} # 读取参数缓存: (motor_id, param_index) -> value
        self.param_read_queue = queue.Queue()
        self.running = True
        
    def read_parameter(self, motor_id: int, param_index: int):
        """
        发送读取参数指令 (Type 17)。
        
        根据文档：
        Type 17 Read: 
        ID: 0x11 (Type) | MasterID (Bit15-8) | TargetID (Bit7-0)
        Data: Index (2B) + StartAddr (2B, 00 00) + DataLen (4B, 00 00 00 00)
        """
        # Type 17
        # Data: Index (2B) + 00 00 + 00 00 00 00
        # 文档示例: 1E 70 00 00 00 00 00 00 (读取 0x701E)
        # Index 是小端序? 0x701E -> 1E 70. 是的。
        
        # ID: 0x11 << 24 | (MasterID << 8) | TargetID
        # 注意: robstride_driver._send_command 会自动处理 ID 组装:
        # can_id = (comm_type << 24) | (extra_data << 8) | device_id
        # 所以 extra_data 应该是 MasterID
        
        # 构建 Data
        # Index (2B Little Endian)
        data = struct.pack('<H', param_index) + b'\x00\x00\x00\x00\x00\x00'
        
        self._send_command(CommunicationType.READ_PARAMETER, self.host_id, motor_id, data)
        
    def write_parameter(self, motor_id: int, param_index: int, value: Any):
        """
        发送写入参数指令 (Type 18)。
        
        Type 18 Write:
        ID: 0x12 (Type) | MasterID (Bit15-8) | TargetID (Bit7-0)
        Data: Index (2B) + Width (2B, unused?) + Data (4B)
        参数数据：低字节在前，高字节在后 (Little Endian)
        """
        param_info = PARAMETER_TABLE.get(param_index)
        if not param_info:
            print(f"未知参数索引: {param_index}")
            return
            
        name, p_type, access, min_v, max_v, desc = param_info
        
        fmt, size = get_pack_format(p_type)
        if not fmt:
            print(f"不支持的参数类型: {p_type}")
            return

        # 限制范围
        if min_v is not None and max_v is not None:
            # 对于 float 类型，避免精度问题
            if p_type == ParamType.FLOAT:
                value = max(min_v, min(value, max_v))
            else:
                value = max(min_v, min(value, max_v))

        # 打包数据
        # Data: Index (2B) + 00 00 (Width/Reserved) + Value (4B)
        # 注意：如果 Value 是 float (4B)，刚好填满。
        # 如果 Value 是 uint8/16，需要填充到 4B 吗？
        # 文档说: "参数数据：低字节在前，高字节在后"。通常是 4 字节对齐。
        # 让我们假设 Value 占用最后 4 字节。
        
        val_bytes = struct.pack(fmt, value)
        # 填充 val_bytes 到 4 字节
        if len(val_bytes) < 4:
            val_bytes += b'\x00' * (4 - len(val_bytes))
            
        # Index (2B) + 00 00 + Value (4B)
        data = struct.pack('<H', param_index) + b'\x00\x00' + val_bytes
            
        self._send_command(CommunicationType.WRITE_PARAMETER, self.host_id, motor_id, data)
            
    def clear_warnings(self, motor_name: str):
        """
        清除警告/故障。
        """
        super().clear_warnings(motor_name)

    def save_parameters(self, motor_id: int):
        """
        保存参数到 EEPROM (Type 22)。
        Data: 01 02 03 04 05 06 07 08
        """
        data = bytes([0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08])
        self._send_command(CommunicationType.SAVE_PARAMETERS, self.host_id, motor_id, data)

    def process_messages(self, max_messages=50):
        """
        重写以处理参数读取响应。
        """
        count = 0
        while count < max_messages:
            frame = self.adapter.read_can_frame()
            if not frame:
                break
                
            can_id, data, cmd, ide, rtr = frame
            if not ide: continue
            
            comm_type = (can_id >> 24) & 0x1F
            
            # 解析参数读取反馈 (Type 17)
            # 接收 ID: 0x11 | Success(Bit23-16) | MotorID(Bit15-8) | MasterID(Bit7-0)
            # robstride_driver 中 extra_data 是 (can_id >> 8) & 0xFFFF -> Success | MotorID
            
            if comm_type == CommunicationType.READ_PARAMETER:
                # 解析 ID
                # extra_data = (can_id >> 8) & 0xFFFF
                # Success = (extra_data >> 8) & 0xFF (0: Success, 1: Fail)
                # MotorID = extra_data & 0xFF
                
                extra_data = (can_id >> 8) & 0xFFFF
                success_flag = (extra_data >> 8) & 0xFF
                motor_id = extra_data & 0xFF
                
                # MasterID = can_id & 0xFF (应该是我们)
                
                if success_flag == 0: # 0 表示成功 (根据文档: "bit23~16:为读取成功01为失败"? 文档有点模糊 "00为读取成功01为失败"通常)
                    # 假设 0 是成功
                    if len(data) >= 8:
                        # Data: Index (2B) + Width (2B) + Value (4B)
                        param_index = struct.unpack('<H', data[0:2])[0]
                        # width = struct.unpack('<H', data[2:4])[0]
                        raw_value = data[4:8]
                        
                        # 根据参数表解析类型
                        param_info = PARAMETER_TABLE.get(param_index)
                        if param_info:
                            name, p_type, access, min_v, max_v, desc = param_info
                            fmt, size = get_pack_format(p_type)
                            if fmt:
                                # 截取对应长度? 或者直接解包 4 字节?
                                # 如果是 uint8，只取 data[4]? 
                                # 文档说: "1字节数据/Byte4以上的数据低字节在前"
                                # struct.unpack 会处理。但是如果 fmt 是 'B'，unpack 需要 1 字节。
                                # 我们可以取 data[4:4+size]
                                try:
                                    val = struct.unpack(fmt, raw_value[:size])[0]
                                    self.parameter_values[(motor_id, param_index)] = val
                                    # print(f"读取参数 {name} (0x{param_index:04X}): {val}")
                                except Exception as e:
                                    print(f"解析参数失败: {e}")
                else:
                    print(f"读取参数失败，错误码: {success_flag}")

            elif comm_type == CommunicationType.OPERATION_STATUS:
                # 处理电机反馈
                extra_data = (can_id >> 8) & 0xFFFF
                motor_id = extra_data & 0xFF
                if motor_id in self.motors_by_id:
                    motor = self.motors_by_id[motor_id]
                    self._parse_feedback(motor, data)
            
            count += 1
