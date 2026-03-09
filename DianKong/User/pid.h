#ifndef USER_PID_H_
#define USER_PID_H_


#include "motor.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

typedef struct
{
      float Kp, Ki, Kd;    // 比例常数，积分常数，微分常数
      float Target;
}PID_Re;
typedef struct
{
	float Target1,Target2,Target3;
}Car_debug;
extern uint8_t C_Data0;
extern int16_t C_Data1;
extern int16_t C_Data2;
typedef struct
{
      float Target_value;  // 目标值
      float Last_Target;  // 上一次目标值
      float Current_value; // 当前值
      float Err;           // 目前误差
      float Last_Err;      // 上一次误差
      float Kp, Ki, Kd;    // 比例常数，积分常数，微分常数
      float Output;        // PID输出，通常作为控制执行器的变量
      float Last_Output;    // 上一次输出
      float Max_Output_Step; //
      float MAX_INTEGRAL;  // 积分饱和的上限
      float integral;      // 积分值
      float OutPut_Limit;  //输出限制
      uint16_t Count;      //计数值
} PID_TypeDef;
extern PID_TypeDef imu_pid;
extern PID_TypeDef Pos_x_pid;
extern PID_TypeDef Pos_y_pid;
//float constrain(float value, float min, float max);
void PID_send(PID_TypeDef *PID1,PID_TypeDef *PID2,PID_TypeDef *PID3);
void getdatas(void);
extern float datas[4];
extern float cmd_P,cmd_I,cmd_D;
extern uint8_t uart1_rxbuff;
extern uint8_t RxBuffer1[12];
float PID_Cal_IMU(float Current, float Target, PID_TypeDef *PID);
float PID_Cal_Pos(float Current, float Target, PID_TypeDef *PID);
void Set_PID(PID_TypeDef *PID, float Kp, float Ki, float Kd, float MAX_INTEGRAL, float OutPut_Limit,float Output_Step);
void PID_Init(PID_TypeDef *PID);
void Set_PID2(PID_TypeDef *PID);
void PID_Receive_Data(uint8_t com_data);
#endif /* USER_PID_H_ */
