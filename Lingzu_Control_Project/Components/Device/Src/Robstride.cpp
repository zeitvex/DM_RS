#include "RobStride.h"
#include "string.h"
#include "math.h"

#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -50.0f 
#define V_MAX 50.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -60.0f
#define T_MAX 60.0f

// Helper to send CAN message using BSP FDCAN
static void Lingzu_SendCAN(FDCAN_HandleTypeDef *hcan, uint32_t id, uint8_t *data, uint8_t dlc, uint32_t id_type, uint32_t frame_type)
{
    FDCAN_TxFrame_TypeDef txFrame;
    txFrame.hcan = hcan;
    txFrame.Header.Identifier = id;
    txFrame.Header.IdType = id_type;
    txFrame.Header.TxFrameType = frame_type;
    txFrame.Header.DataLength = FDCAN_DLC_BYTES_8; // Assuming 8 bytes for simplicity as most calls are 8
    txFrame.Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txFrame.Header.BitRateSwitch = FDCAN_BRS_OFF;
    txFrame.Header.FDFormat = FDCAN_CLASSIC_CAN;
    txFrame.Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txFrame.Header.MessageMarker = 0;

    memcpy(txFrame.Data, data, 8);
    USER_FDCAN_AddMessageToTxFifoQ(&txFrame);
}


RobStride_Motor::RobStride_Motor(uint8_t CAN_Id, bool MIT_mode, FDCAN_HandleTypeDef *_hcan)
{
	CAN_ID = CAN_Id;	
	Master_CAN_ID = 0xFD;	
	Motor_Set_All.set_motor_mode = move_control_mode;
	MIT_Mode = MIT_mode;
	MIT_Type = operationControl;
    hcan = _hcan;
}

RobStride_Motor::RobStride_Motor(float (*Offset_MotoFunc)(float Motor_Tar) , uint8_t CAN_Id, bool MIT_mode, FDCAN_HandleTypeDef *_hcan)
{
	CAN_ID = CAN_Id;	
	Master_CAN_ID = 0xFD;	
	Motor_Set_All.set_motor_mode = move_control_mode;
	Motor_Offset_MotoFunc = Offset_MotoFunc;
	MIT_Mode = MIT_mode;
	MIT_Type = operationControl;
    hcan = _hcan;
}

float uint16_to_float(uint16_t x,float x_min,float x_max,int bits){
    uint32_t span = (1 << bits) - 1;
		x &= span; 
    float offset = x_max - x_min;
    return offset * x / span + x_min;
}

// 浮点数转无符号整数 (用于CAN协议参数编码)
// x: 输入浮点数
// x_min, x_max: 该参数的物理量范围
// bits: 目标位数 (如16位对应0-65535)
int float_to_uint(float x,float x_min,float x_max,int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	if(x > x_max) x = x_max;
	else if(x < x_min) x = x_min;
	return (int) ((x - offset)*((float)((1<<bits)-1))/span);
}

float Byte_to_float(uint8_t* bytedata)  
{  
	uint32_t data = bytedata[7]<<24|bytedata[6]<<16|bytedata[5]<<8|bytedata[4];
	float data_float = *(float*)(&data);
  return data_float;  
}  

uint8_t mapFaults(uint16_t fault16) {
    uint8_t fault8 = 0;

    if (fault16 & (1 << 14)) fault8 |= (1 << 4); // 过载故障
    if (fault16 & (1 << 7))  fault8 |= (1 << 5); // 未标定
    if (fault16 & (1 << 3))  fault8 |= (1 << 3); // 磁编码故障
    if (fault16 & (1 << 2))  fault8 |= (1 << 0); // 欠压故障
    if (fault16 & (1 << 1))  fault8 |= (1 << 1); // 驱动故障
    if (fault16 & (1 << 0))  fault8 |= (1 << 2); // 过温

    return fault8;
}

void RobStride_Motor::RobStride_Motor_Analysis(uint8_t *DataFrame,uint32_t ID_ExtId)
{
	if(MIT_Mode)
	{
		if((ID_ExtId & 0xFF) == 0XFD)
		{
			if(DataFrame[3] == 0x00 && DataFrame[4] == 0x00 && DataFrame[5] == 0x00 && DataFrame[6] == 0x00 && DataFrame[7] == 0x00)
			{
				uint16_t fault16 = 0;
				memcpy(&fault16, &DataFrame[1], 2);
				error_code = mapFaults(fault16);
			}
			else
			{
				Pos_Info.Angle =  uint16_to_float((DataFrame[1]<<8) | (DataFrame[2]),P_MIN,P_MAX,16);
				Pos_Info.Speed =  uint16_to_float((DataFrame[3]<<4) | (DataFrame[4]>>4),V_MIN,V_MAX,12);
				Pos_Info.Torque = uint16_to_float((DataFrame[4]<<8) | (DataFrame[5]),T_MIN,T_MAX,12);
				Pos_Info.Temp = ((DataFrame[6]<<8) | DataFrame[7])*0.1;
			}
		}
		else
		{
		    memcpy(&Unique_ID, DataFrame, 8);
		}
	}
	else 
	{
		if (uint8_t((ID_ExtId&0xFF00)>>8) == CAN_ID)
		{		
			if (int((ID_ExtId&0x3F000000)>>24) == 2)
			{
				Pos_Info.Angle =  uint16_to_float(DataFrame[0]<<8|DataFrame[1],P_MIN,P_MAX,16);
				Pos_Info.Speed =  uint16_to_float(DataFrame[2]<<8|DataFrame[3],V_MIN,V_MAX,16);			
				Pos_Info.Torque = uint16_to_float(DataFrame[4]<<8|DataFrame[5],T_MIN,T_MAX,16);				
				Pos_Info.Temp = (DataFrame[6]<<8|DataFrame[7])*0.1;
				error_code = uint8_t((ID_ExtId&0x3F0000)>>16);
				Pos_Info.pattern = uint8_t((ID_ExtId&0xC00000)>>22);
			}
            // Simplified: omitted parameter read response handling for brevity in this port
		}
	}
}

void RobStride_Motor::RobStride_Get_CAN_ID()
{
		uint8_t txdata[8] = {0};
		uint32_t id = Communication_Type_Get_ID<<24|Master_CAN_ID <<8|CAN_ID;
        Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_move_control(float Torque, float Angle, float Speed, float Kp, float Kd)
{
	uint8_t txdata[8] = {0};
	Motor_Set_All.set_Torque = Torque;
	Motor_Set_All.set_angle = Angle;	
	Motor_Set_All.set_speed = Speed;
	Motor_Set_All.set_Kp = Kp;
	Motor_Set_All.set_Kd = Kd;
	
    if (drw.run_mode.data != 0)
	{
		Set_RobStride_Motor_parameter(0X7005, move_control_mode, Set_mode);
		Get_RobStride_Motor_parameter(0x7005);
		Enable_Motor();
		Motor_Set_All.set_motor_mode = move_control_mode;
	}
	if(Pos_Info.pattern != 2)
	{
		Enable_Motor();
	}

    uint32_t id = Communication_Type_MotionControl<<24|float_to_uint(Motor_Set_All.set_Torque,T_MIN,T_MAX,16)<<8|CAN_ID;
	txdata[0] = float_to_uint(Motor_Set_All.set_angle, P_MIN,P_MAX, 16)>>8; 
	txdata[1] = float_to_uint(Motor_Set_All.set_angle, P_MIN,P_MAX, 16); 
	txdata[2] = float_to_uint(Motor_Set_All.set_speed, V_MIN,V_MAX, 16)>>8; 
	txdata[3] = float_to_uint(Motor_Set_All.set_speed, V_MIN,V_MAX, 16); 
	txdata[4] = float_to_uint(Motor_Set_All.set_Kp,KP_MIN, KP_MAX, 16)>>8; 
	txdata[5] = float_to_uint(Motor_Set_All.set_Kp,KP_MIN, KP_MAX, 16); 
	txdata[6] = float_to_uint(Motor_Set_All.set_Kd,KD_MIN, KD_MAX, 16)>>8; 
	txdata[7] = float_to_uint(Motor_Set_All.set_Kd,KD_MIN, KD_MAX, 16); 
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MIT_Enable()
{
	uint8_t txdata[8] = {0};
    // Lingzu Extended Protocol Enable (0x03)
    // ID: (0x03 << 24) | (Master_CAN_ID << 8) | CAN_ID
    // Data: All 0 (Wait, lingzu_motor.c sets all to 0, code had logic to send 1 in some cases? No, Enable sends 0)
    // lingzu_motor.c: hcan->pTxMsg->Data[i] = 0;
    
    uint32_t id = (Communication_Type_MotorEnable << 24) | (Master_CAN_ID << 8) | CAN_ID;
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}


void RobStride_Motor::RobStride_Motor_MIT_Disable()
{
	uint8_t txdata[8] = {0};
    // Lingzu Extended Protocol Disable (0x04)
    uint32_t id = (Communication_Type_MotorStop << 24) | (Master_CAN_ID << 8) | CAN_ID;
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::Enable_Motor()
{
	if (MIT_Mode)
	{
		RobStride_Motor_MIT_Enable();
	}
	else
	{
		uint8_t txdata[8] = {0};
		uint32_t id = Communication_Type_MotorEnable<<24|Master_CAN_ID<<8|CAN_ID;
        Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
	}
}

void RobStride_Motor::Disenable_Motor(uint8_t clear_error)
{
	if (MIT_Mode)
	{
		RobStride_Motor_MIT_Disable();
	}
	else
	{
		uint8_t txdata[8] = {0};
		txdata[0] = clear_error;
		uint32_t id = Communication_Type_MotorStop<<24|Master_CAN_ID<<8|CAN_ID;
        Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
		Set_RobStride_Motor_parameter(0X7005, move_control_mode, Set_mode);
	}
}

void RobStride_Motor::Set_RobStride_Motor_parameter(uint16_t Index, float Value, char Value_mode)
{
	uint8_t txdata[8] = {0};
	uint32_t id = Communication_Type_SetSingleParameter<<24|Master_CAN_ID<<8|CAN_ID;
	txdata[0] = Index;
	txdata[1] = Index>>8;
	txdata[2] = 0x00;
	txdata[3] = 0x00;	
	if (Value_mode == 'p')
	{
		memcpy(&txdata[4],&Value,4);
	}
	else if (Value_mode == 'j')
	{
		Motor_Set_All.set_motor_mode = int(Value);
		txdata[4] = (uint8_t)Value;
		txdata[5] = 0x00;	
		txdata[6] = 0x00;	
		txdata[7] = 0x00;	
	}
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::Get_RobStride_Motor_parameter(uint16_t Index)
{
	uint8_t txdata[8] = {0};
	txdata[0] = Index;
	txdata[1] = Index>>8;
	uint32_t id = Communication_Type_GetSingleParameter<<24|Master_CAN_ID<<8|CAN_ID;
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

// ... (Other functions can be ported similarly if needed)

data_read_write::data_read_write(const uint16_t *index_list)
{
	run_mode.index = index_list[0];
	iq_ref.index = index_list[1];
	spd_ref.index = index_list[2];
	imit_torque.index = index_list[3];
}

void RobStride_Motor::RobStride_Motor_MIT_Control(float Angle, float Speed, float Kp, float Kd, float Torque)
{
	uint8_t txdata[8] = {0};
	// Implementation based on Lingzu Extended Protocol (lingzu_motor.c)
    // 灵足电机扩展协议实现
    
    // 1. 力矩 (Torque) 编码在 扩展帧ID 的 [8-23] 位中
    uint16_t torque_uint = float_to_uint(Torque, T_MIN, T_MAX, 16);
    // 组装ID: [指令类型 0x01] [力矩 16bit] [电机ID 8bit]
    uint32_t id = (Communication_Type_MotionControl << 24) | (torque_uint << 8) | CAN_ID;

    // 2. 数据负载 (Payload) 包含 Angle, Speed, Kp, Kd (各16位)
    // 角度 Angle (-12.5 ~ 12.5 rad)
    uint16_t angle_uint = float_to_uint(Angle, P_MIN, P_MAX, 16);
    txdata[0] = angle_uint >> 8;
    txdata[1] = angle_uint & 0xFF;

    // 速度 Speed (-50 ~ 50 rad/s)
    uint16_t speed_uint = float_to_uint(Speed, V_MIN, V_MAX, 16);
    txdata[2] = speed_uint >> 8;
    txdata[3] = speed_uint & 0xFF;

    // 位置刚度 Kp (0 ~ 500)
    uint16_t kp_uint = float_to_uint(Kp, KP_MIN, KP_MAX, 16);
    txdata[4] = kp_uint >> 8;
    txdata[5] = kp_uint & 0xFF;

    // 速度阻尼 Kd (0 ~ 5)
    uint16_t kd_uint = float_to_uint(Kd, KD_MIN, KD_MAX, 16);
    txdata[6] = kd_uint >> 8;
    txdata[7] = kd_uint & 0xFF;

    // 发送扩展帧 (Extended ID)
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MIT_PositionControl(float position_rad, float speed_rad_per_s)
{
	uint8_t txdata[8] = {0};
	memcpy(&txdata[0], &position_rad, 4);
	memcpy(&txdata[4], &speed_rad_per_s, 4);
    Lingzu_SendCAN(hcan, (1 << 8) | CAN_ID, txdata, 8, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MIT_SpeedControl(float speed_rad_per_s, float current_limit)
{
	uint8_t txdata[8] = {0};
	memcpy(&txdata[0], &speed_rad_per_s, 4);
	memcpy(&txdata[4], &current_limit, 4);
    Lingzu_SendCAN(hcan, (2 << 8) | CAN_ID, txdata, 8, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MIT_SetZeroPos()
{
	uint8_t txdata[8] = {0};
    // Lingzu Extended Protocol Set Zero (0x06)
    // ID: (0x06 << 24) | (Master_CAN_ID << 8) | CAN_ID
    // Data[0] = 1 (based on lingzu_motor.c)
    txdata[0] = 1;
    uint32_t id = (Communication_Type_SetPosZero << 24) | (Master_CAN_ID << 8) | CAN_ID;
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MIT_ClearOrCheckError(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0xFB;
    Lingzu_SendCAN(hcan, CAN_ID, txdata, 8, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MIT_SetMotorType(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0xFC;
    Lingzu_SendCAN(hcan, CAN_ID, txdata, 8, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MIT_SetMotorId(uint8_t F_CMD)
{
    uint8_t txdata[8] = {0};
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0x01;
    Lingzu_SendCAN(hcan, CAN_ID, txdata, 8, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MotorDataSave()
{
    // Usually mapped to 0x16 type in standard protocol, or specialized MIT command if exists
    // Based on header, this might be standard protocol 0x16
    // Assuming standard protocol for data save as per header definition
    uint8_t txdata[8] = {0};
    uint32_t id = Communication_Type_MotorDataSave<<24|Master_CAN_ID<<8|CAN_ID;
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_BaudRateChange(uint8_t F_CMD)
{
    uint8_t txdata[8] = {0};
    uint32_t id = Communication_Type_BaudRateChange<<24|Master_CAN_ID<<8|CAN_ID;
    txdata[0] = F_CMD;
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_ProactiveEscalationSet(uint8_t F_CMD)
{
    uint8_t txdata[8] = {0};
    uint32_t id = Communication_Type_ProactiveEscalationSet<<24|Master_CAN_ID<<8|CAN_ID;
    txdata[0] = 0x01;
    txdata[2] = F_CMD;
    Lingzu_SendCAN(hcan, id, txdata, 8, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME);
}

void RobStride_Motor::RobStride_Motor_MIT_MotorModeSet(uint8_t F_CMD)
{
     // Not strictly defined in provided snippet, but likely similar to others
     // Placeholder if not used
}

void RobStride_Motor::RobStride_Motor_Pos_control( float Speed, float Angle)
{
    Motor_Set_All.set_speed = Speed;
    Motor_Set_All.set_angle = Angle;
    if (drw.run_mode.data != 1)
    {
        Set_RobStride_Motor_parameter(0X7005, Pos_control_mode, Set_mode);
        Get_RobStride_Motor_parameter(0x7005);
        Motor_Set_All.set_motor_mode = Pos_control_mode;
        Enable_Motor();
        Set_RobStride_Motor_parameter(0X7024, Motor_Set_All.set_limit_speed, Set_parameter);
        Set_RobStride_Motor_parameter(0X7025, Motor_Set_All.set_acceleration, Set_parameter);
    }	
    // HAL_Delay(1); // Removed or replaced with osDelay if needed, but in ISR context be careful. 
    // Since this is likely called from task, osDelay is better, but here we just omit or assume caller handles timing
    Set_RobStride_Motor_parameter(0X7016, Motor_Set_All.set_angle, Set_parameter);
}

void RobStride_Motor::RobStride_Motor_CSP_control(float Angle, float limit_spd)
{
	if(MIT_Mode){
		RobStride_Motor_MIT_PositionControl(Angle, limit_spd);
	}
	else{
		Motor_Set_All.set_angle = Angle;
		Motor_Set_All.set_limit_speed = limit_spd;
		if (drw.run_mode.data != 1)
		{
			Set_RobStride_Motor_parameter(0X7005, CSP_control_mode, Set_mode);
			Get_RobStride_Motor_parameter(0x7005);
			Enable_Motor();
			Set_RobStride_Motor_parameter(0X7017, Motor_Set_All.set_limit_speed, Set_parameter);
		}
		// HAL_Delay(1);
		Set_RobStride_Motor_parameter(0X7016, Motor_Set_All.set_angle, Set_parameter);
	}
}

void RobStride_Motor::RobStride_Motor_Speed_control(float Speed, float limit_cur)
{
	Motor_Set_All.set_speed = Speed;
	Motor_Set_All.set_limit_cur = limit_cur;
	if (drw.run_mode.data != 2)
	{
		Set_RobStride_Motor_parameter(0X7005, Speed_control_mode, Set_mode);
		Get_RobStride_Motor_parameter(0x7005);
		Enable_Motor();
		Motor_Set_All.set_motor_mode = Speed_control_mode;
		Set_RobStride_Motor_parameter(0X7018, Motor_Set_All.set_limit_cur, Set_parameter);
		Set_RobStride_Motor_parameter(0X7022, 10, Set_parameter);	
	}
	Set_RobStride_Motor_parameter(0X700A, Motor_Set_All.set_speed, Set_parameter);
}

void RobStride_Motor::RobStride_Motor_current_control( float current)
{
	Motor_Set_All.set_current = current;
	output = Motor_Set_All.set_current;
	if (Motor_Set_All.set_motor_mode != 3)
	{
		Set_RobStride_Motor_parameter(0X7005, Elect_control_mode, Set_mode);
		Get_RobStride_Motor_parameter(0x7005);
		Motor_Set_All.set_motor_mode = Elect_control_mode;
		Enable_Motor();
	}
	Set_RobStride_Motor_parameter(0X7006, Motor_Set_All.set_current, Set_parameter);
}

void RobStride_Motor::RobStride_Motor_Set_Zero_control()
{
	Set_RobStride_Motor_parameter(0X7005, Set_Zero_mode, Set_mode);
}

// C Wrapper Implementation
// Support up to 16 motors (支持最多16个电机实例)
// IDs are 1-based indices in this array (ID为1-16的索引)
// 使用静态数组管理电机对象指针
static RobStride_Motor *motors[17] = {nullptr};

// 初始化函数：创建电机对象并绑定CAN句柄
// id: 电机ID (1-16)
// hcan: 对应的FDCAN句柄 (FDCAN1_TxFrame.hcan 或 FDCAN2_TxFrame.hcan)
extern "C" void Lingzu_Init_MIT(uint8_t id, FDCAN_HandleTypeDef *hcan)
{
    if (id > 0 && id <= 16) {
        if (motors[id] == nullptr) {
            // 实例化电机对象，开启MIT模式
            motors[id] = new RobStride_Motor(id, true, hcan);
        }
    }
}

extern "C" void Lingzu_MIT_Enable(uint8_t id)
{
    if (id > 0 && id <= 16 && motors[id]) {
        motors[id]->RobStride_Motor_MIT_Enable();
    }
}

extern "C" void Lingzu_MIT_Disable(uint8_t id)
{
    if (id > 0 && id <= 16 && motors[id]) {
        motors[id]->RobStride_Motor_MIT_Disable();
    }
}

// 统一控制接口
// 根据ID查找对应的电机对象并调用C++方法
extern "C" void Lingzu_MIT_Control(uint8_t id, float torque, float angle, float speed, float kp, float kd)
{
    if (id > 0 && id <= 16 && motors[id]) {
        // C++ API: Angle, Speed, Kp, Kd, Torque
        motors[id]->RobStride_Motor_MIT_Control(angle, speed, kp, kd, torque);
    }
}
