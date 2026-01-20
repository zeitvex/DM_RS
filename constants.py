import numpy as np

class CommunicationType:
    GET_DEVICE_ID       = 0
    OPERATION_CONTROL   = 1  # MIT 控制模式
    OPERATION_STATUS    = 2  # 反馈数据
    ENABLE              = 3  # 使能
    DISABLE             = 4  # 失能
    SET_ZERO_POSITION   = 6  # 设置零点
    SET_DEVICE_ID       = 7
    READ_PARAMETER      = 17
    WRITE_PARAMETER     = 18
    FAULT_REPORT        = 21
    SAVE_PARAMETERS     = 22
    SET_BAUDRATE        = 23
    SET_CAN_ID          = 7 # 基于 bus.py 中的用法重新映射 (write_id 使用 SET_CAN_ID, protocol.py 中 SET_DEVICE_ID=7)

class ParameterType:
    # 通用参数
    MECHANICAL_POSITION = (0x7019, np.float32)
    MECHANICAL_VELOCITY = (0x701B, np.float32)
    CURRENT_KP          = (0x7010, np.float32)
    CURRENT_KI          = (0x7011, np.float32)
    POSITION_KP         = (0x701E, np.float32)
    VELOCITY_KP         = (0x701F, np.float32)
    VELOCITY_KI         = (0x7020, np.float32)

# 电机参数表
MODEL_MIT_POSITION_TABLE = {
    "rs-00": 4 * np.pi, "rs-01": 4 * np.pi, "rs-02": 4 * np.pi,
    "rs-03": 4 * np.pi, "rs-04": 4 * np.pi, "rs-05": 4 * np.pi, "rs-06": 4 * np.pi,
}

MODEL_MIT_VELOCITY_TABLE = {
    "rs-00": 50, "rs-01": 44, "rs-02": 44,
    "rs-03": 50, "rs-04": 15, "rs-05": 33, "rs-06": 20,
}

MODEL_MIT_TORQUE_TABLE = {
    "rs-00": 17, "rs-01": 17, "rs-02": 17,
    "rs-03": 60, "rs-04": 120, "rs-05": 17, "rs-06": 60,
}

MODEL_MIT_KP_TABLE = {
    "rs-00": 500.0, "rs-01": 500.0, "rs-02": 500.0,
    "rs-03": 5000.0, "rs-04": 5000.0, "rs-05": 500.0, "rs-06": 5000.0,
}

MODEL_MIT_KD_TABLE = {
    "rs-00": 5.0, "rs-01": 5.0, "rs-02": 5.0,
    "rs-03": 100.0, "rs-04": 100.0, "rs-05": 5.0, "rs-06": 100.0,
}
