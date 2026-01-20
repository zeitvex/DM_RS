
import struct

class ParamType:
    STRING = 'string'
    UINT8 = 'uint8'
    UINT16 = 'uint16'
    UINT32 = 'uint32'
    INT16 = 'int16'
    INT32 = 'int32'
    FLOAT = 'float'

class Access:
    RO = 'RO' # 只读
    RW = 'RW' # 读写
    WO = 'WO' # 只写

# 参数表 (来自最新文档)
PARAMETER_TABLE = {
    0x7005: ("run_mode", ParamType.UINT8, Access.RW, 0, 4, "运行模式"),
    0x7006: ("iq_ref", ParamType.FLOAT, Access.RW, -11, 11, "电流模式 Iq 指令"),
    0x700A: ("spd_ref", ParamType.FLOAT, Access.RW, -50, 50, "转速模式转速指令"),
    0x700B: ("limit_torque", ParamType.FLOAT, Access.RW, 0, 6, "转矩限制"),
    0x7010: ("cur_kp", ParamType.FLOAT, Access.RW, 0, 500, "电流 Kp"),
    0x7011: ("cur_ki", ParamType.FLOAT, Access.RW, 0, 500, "电流 Ki"),
    0x7014: ("cur_filt_gain", ParamType.FLOAT, Access.RW, 0, 1.0, "电流滤波系数"),
    0x7016: ("loc_ref", ParamType.FLOAT, Access.RW, None, None, "位置模式角度指令"),
    0x7017: ("limit_spd", ParamType.FLOAT, Access.RW, 0, 50, "位置模式速度限制"),
    0x7018: ("limit_cur", ParamType.FLOAT, Access.RW, 0, 11, "位置/速度模式电流限制"),
    0x7019: ("mechPos", ParamType.FLOAT, Access.RO, None, None, "负载侧机械角度"),
    0x701A: ("iqf", ParamType.FLOAT, Access.RO, -11, 11, "Iq 滤波值"),
    0x701B: ("mechVel", ParamType.FLOAT, Access.RO, -50, 50, "负载侧转速"),
    0x701C: ("VBUS", ParamType.FLOAT, Access.RO, None, None, "总线电压"),
    0x701E: ("loc_kp", ParamType.FLOAT, Access.RW, 0, 500, "位置环 Kp"),
    0x701F: ("spd_kp", ParamType.FLOAT, Access.RW, 0, 500, "速度环 Kp"),
    0x7020: ("spd_ki", ParamType.FLOAT, Access.RW, 0, 500, "速度环 Ki"),
    0x7021: ("spd_filt_gain", ParamType.FLOAT, Access.RW, 0, 1.0, "速度滤波增益"),
    0x7022: ("acc_rad", ParamType.FLOAT, Access.RW, 0, None, "速度模式加速度"),
    0x7024: ("vel_max", ParamType.FLOAT, Access.RW, 0, None, "位置模式(PP)速度"),
    0x7025: ("acc_set", ParamType.FLOAT, Access.RW, 0, None, "位置模式(PP)加速度"),
    0x7026: ("EPSCAN_time", ParamType.UINT16, Access.RW, 0, None, "上报时间设置"),
    0x7028: ("canTimeout", ParamType.UINT32, Access.RW, 0, None, "CAN超时阈值"),
    0x7029: ("zero_sta", ParamType.UINT8, Access.RW, 0, 1, "零点标记位"),
}

def get_pack_format(param_type):
    if param_type == ParamType.UINT8:
        return '<B', 1
    elif param_type == ParamType.UINT16:
        return '<H', 2
    elif param_type == ParamType.UINT32:
        return '<I', 4
    elif param_type == ParamType.INT16:
        return '<h', 2
    elif param_type == ParamType.INT32:
        return '<i', 4
    elif param_type == ParamType.FLOAT:
        return '<f', 4
    return None, 0
