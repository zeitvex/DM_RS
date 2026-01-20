/**
  ******************************************************************************
  * @file           : Control_Task.c
  * @brief          : Control task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.1
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "Control_Task.h"
#include "cmsis_os.h"
#include "Control_Task.h"
#include "bsp_uart.h"
#include "Remote_Control.h"
#include "PID.h"
#include "Motor.h"
#include "arm_math.h"
#include "Robstride.h"

static void Control_Init(Control_Info_Typedef *Control_Info);
static void Control_Measure_Update(Control_Info_Typedef *Control_Info);
static void Control_Target_Update(Control_Info_Typedef *Control_Info);
static void Control_Info_Update(Control_Info_Typedef *Control_Info);

Control_Info_Typedef Control_Info;
//                                  KP   KI   KD  Alpha Deadband  I_MAX   Output_MAX
static float Chassis_PID_Param[7] = {13.f,0.1f,0.f,0.f,  0.f,      5000.f,  12000.f};

PID_Info_TypeDef Chassis_PID;
static bool lingzu_enabled = false;
static uint32_t auto_test_tick = 0;

void Control_Task(void const * argument)
{
  /* USER CODE BEGIN Control_Task */
  TickType_t Control_Task_SysTick = 0;
  
	Control_Init(&Control_Info);
 /* Infinite loop */
	for(;;)
  {
		Control_Task_SysTick = osKernelSysTick();

		
	  Control_Measure_Update(&Control_Info);
		Control_Target_Update(&Control_Info);
    Control_Info_Update(&Control_Info);
    USART_Vofa_Justfloat_Transmit(Control_Info.Measure.Chassis_Velocity,0.f,0.f);
		
    // Lingzu Motor Auto Test Logic (MIT Mode)
    // 灵足电机自动测试逻辑 (MIT模式)
    auto_test_tick++;
    if (auto_test_tick > 2000) { // Start after 2 seconds (2秒后开始)
        if (!lingzu_enabled) {
            // Enable all 8 motors (使能所有8个电机)
            for(uint8_t i=1; i<=8; i++) {
                Lingzu_MIT_Enable(i);
            }
            lingzu_enabled = true;
        }
        
        // Control Motors 1-4 (CAN1)
        // 控制CAN1上的电机 (ID 1-4)
        for(uint8_t i=1; i<=4; i++) {
            // Rotate at 2.0 rad/s (以2.0 rad/s速度旋转)
            // Params: id, torque=0, angle=0, speed=2.0, kp=0, kd=2.0
            Lingzu_MIT_Control(i, 0.0f, 0.0f, 2.0f, 0.0f, 2.0f);
        }
        
        // Control Motors 5-8 (CAN2)
        // 控制CAN2上的电机 (ID 5-8)
        for(uint8_t i=5; i<=8; i++) {
             // Rotate at 2.0 rad/s
            Lingzu_MIT_Control(i, 0.0f, 0.0f, 2.0f, 0.0f, 2.0f);
        }
    }
 
		osDelay(1);
  }
}
  /* USER CODE END Control_Task */

static void Control_Init(Control_Info_Typedef *Control_Info){

  PID_Init(&Chassis_PID,PID_POSITION,Chassis_PID_Param);
  // 初始化CAN1总线上的电机 (ID 1-4)
  // Initialize Motors 1-4 on CAN1
  for(uint8_t i=1; i<=4; i++) {
      Lingzu_Init_MIT(i, FDCAN1_TxFrame.hcan);
  }
  // 初始化CAN2总线上的电机 (ID 5-8)
  // Initialize Motors 5-8 on CAN2
  for(uint8_t i=5; i<=8; i++) {
      Lingzu_Init_MIT(i, FDCAN2_TxFrame.hcan);
  }
}

static void Control_Measure_Update(Control_Info_Typedef *Control_Info){

  Control_Info->Measure.Chassis_Velocity = Chassis_Motor[0].Data.Velocity;

}

static void Control_Target_Update(Control_Info_Typedef *Control_Info){

  Control_Info->Target.Chassis_Velocity = remote_ctrl.rc.ch[3] * 5.f;


}

static void Control_Info_Update(Control_Info_Typedef *Control_Info){
  
   PID_Calculate(&Chassis_PID, Control_Info->Target.Chassis_Velocity, Control_Info->Measure.Chassis_Velocity);

	 Control_Info->SendValue[0] = (int16_t)(Chassis_PID.Output);
	
}

static float FivePower(float NowTime,float UseTime){
     
	  float Time = (NowTime/UseTime);
	     
    return 10*powf(Time,3) - 15*powf(Time,4) + 6*powf(Time,5);


}
	