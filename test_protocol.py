
import time
import struct
import queue
import threading
from typing import Any
from robstride_driver import RobStrideDriver
from constants import CommunicationType
from gui_utils import PARAMETER_TABLE, ParamType

class ProtocolTester:
    def __init__(self, port, motor_id=55):
        self.port = port
        self.motor_id = motor_id
        self.driver = RobStrideDriver(port, debug=True)
        self.host_id = 0xFD
        self.running = True
        self.responses = queue.Queue()

    def start(self):
        try:
            self.driver.connect()
            print(f"Connected to {self.port}")
            
            # 启动监听线程
            self.listener_thread = threading.Thread(target=self._listen_loop, daemon=True)
            self.listener_thread.start()
            
            # 测试流程
            self.test_read_param()
            # self.test_write_param() # Be careful writing parameters
            
        except Exception as e:
            print(f"Error: {e}")
        finally:
            self.running = False
            time.sleep(0.5)
            self.driver.disconnect()

    def _listen_loop(self):
        while self.running:
            frame = self.driver.adapter.read_can_frame()
            if frame:
                can_id, data, cmd, ide, rtr = frame
                if ide:
                    comm_type = (can_id >> 24) & 0x1F
                    extra_data = (can_id >> 8) & 0xFFFF
                    sender_id = extra_data & 0xFF # In some cases
                    
                    print(f"[RX] ID={can_id:08X} Type={comm_type} Data={data.hex()}")
                    
                    if comm_type == CommunicationType.READ_PARAMETER: # 17
                         self.responses.put(("READ", data))
                    elif comm_type == CommunicationType.WRITE_PARAMETER: # 18
                         self.responses.put(("WRITE", data))

    def test_read_param(self):
        # Test reading loc_kp (0x701E)
        idx = 0x701E
        print(f"\n--- Testing READ Parameter 0x{idx:04X} (loc_kp) ---")
        
        # Type 17 Read
        # ID: 0x11 | MasterID (0xFD) | TargetID (0x37 = 55)
        # Data: 1E 70 00 00 00 00 00 00
        
        data = struct.pack('<H', idx) + b'\x00\x00\x00\x00\x00\x00'
        
        # Manually send to verify ID construction
        extra_data = (self.host_id << 8) | self.motor_id # Wait, ID structure check
        # robstride_driver: can_id = (comm_type << 24) | (extra_data << 8) | device_id
        # We want ID: 11 | FD | 37  (Target ID in bits 7-0, Master in 15-8 ?)
        
        # Document says for Read Request:
        # Bit15-8: MasterID
        # Bit7-0: TargetID
        
        # driver._send_command(type, extra_data, device_id)
        # can_id = (type << 24) | (extra_data << 8) | device_id
        # So extra_data should be MasterID, device_id should be TargetID.
        
        self.driver._send_command(CommunicationType.READ_PARAMETER, self.host_id, self.motor_id, data)
        
        try:
            resp_type, resp_data = self.responses.get(timeout=2.0)
            if resp_type == "READ":
                # Parse response
                # Data: Index (2B) + Width (2B) + Value (4B)
                r_idx = struct.unpack('<H', resp_data[0:2])[0]
                r_val = struct.unpack('<f', resp_data[4:8])[0]
                print(f"READ Response: Index=0x{r_idx:04X}, Value={r_val}")
        except queue.Empty:
            print("Timeout waiting for READ response")

if __name__ == "__main__":
    # Use COM9 as requested
    tester = ProtocolTester("COM9", motor_id=55)
    tester.start()
