#include "pid.h"

uint8_t RxBuffer1[12] = {0};
uint8_t uart1_rxbuff;
PID_Re PID_RE = {0};
Car_debug car1 ={0};
uint8_t C_Data0 = 0;
int16_t C_Data1;
int16_t C_Data2;
PID_TypeDef imu_pid;
PID_TypeDef Pos_x_pid;
PID_TypeDef Pos_y_pid;
void Set_Car(void);
void PID_Init(PID_TypeDef *PID)
{
	PID->integral = 0;
    PID->Target_value = 0.0;
    PID->Current_value = 0.0;
    PID->Err = 0.0;
    PID->Last_Err = 0.0;
    PID->Output = 0.0;
    PID->integral = 0.0;
}



void Set_PID(PID_TypeDef *PID, float Kp, float Ki, float Kd, float MAX_INTEGRAL, float OutPut_Limit,float Output_Step)
{
      PID->Kp = Kp;
      PID->Ki = Ki;
      PID->Kd = Kd;
      PID->MAX_INTEGRAL = MAX_INTEGRAL;
      PID->OutPut_Limit = OutPut_Limit;
      PID->Max_Output_Step = Output_Step;

}
void Set_PID2(PID_TypeDef *PID)
{
	PID->Kp = PID_RE.Kp;
	PID->Ki = PID_RE.Ki;
	PID->Kd = PID_RE.Kd;
}

void Set_Car(void)
{
	C_Data0 = car1.Target1;
	C_Data1 = car1.Target2;
	C_Data2 = car1.Target3;
}

float PID_Cal_IMU(float Current, float Target, PID_TypeDef *PID)
{
    PID->Current_value = Current;
    PID->Target_value = Target;
    PID->Err = PID->Target_value - PID->Current_value;

    // 目标值变化时重置加速状态
    if(PID->Target_value != PID->Last_Target){
        PID->Last_Target = PID->Target_value;
        PID->Last_Output = PID->Output; // 从当前输出开始加速
    }

    // 死区处理
    if ((PID->Err >= -0.1f) && (PID->Err <= 0.1f))
        PID->Err = 0;

    // PID计算
    float P = PID->Kp * PID->Err;

    // 积分处理
    PID->integral += PID->Err;
    PID->integral = PID->integral > PID->MAX_INTEGRAL ? PID->MAX_INTEGRAL :
                   (PID->integral < -PID->MAX_INTEGRAL ? -PID->MAX_INTEGRAL : PID->integral);
    float I = PID->Ki * PID->integral;

    // 微分处理
    float D = PID->Kd * (PID->Err - PID->Last_Err);

    // 计算原始输出
    float desired_output = P + I + D;

    /* 加减速处理 */
    // 1. 计算允许的输出变化量
    float output_step = desired_output - PID->Output;

    // 2. 应用变化率限制
    if(output_step > PID->Max_Output_Step)
        desired_output = PID->Output + PID->Max_Output_Step;
    else if(output_step < -PID->Max_Output_Step)
        desired_output = PID->Output - PID->Max_Output_Step;

    /* 输出限幅处理 */
    // 正向限幅
    if(desired_output > PID->OutPut_Limit){
        desired_output = PID->OutPut_Limit;
        PID->integral = 0; // 抗积分饱和
    }
    // 负向限幅
    else if(desired_output < -PID->OutPut_Limit){
        desired_output = -PID->OutPut_Limit;
        PID->integral = 0;
    }

    // 更新状态
    PID->Output = desired_output;
    PID->Last_Err = PID->Err;

    return PID->Output;
}


float PID_Cal_Pos(float Current, float Target, PID_TypeDef *PID)
{
    PID->Current_value = Current;
    PID->Target_value = Target;
    PID->Err = PID->Target_value - PID->Current_value;

    // 目标值变化时重置加速状态
    if(PID->Target_value != PID->Last_Target){
        PID->Last_Target = PID->Target_value;
        PID->Last_Output = PID->Output; // 从当前输出开始加速
    }

    // 死区处理
    if ((PID->Err >= -0.1f) && (PID->Err <= 0.1f))
        PID->Err = 0;

    // PID计算
    float P = PID->Kp * PID->Err;

    // 积分处理
    PID->integral += PID->Err;
    PID->integral = PID->integral > PID->MAX_INTEGRAL ? PID->MAX_INTEGRAL :
                   (PID->integral < -PID->MAX_INTEGRAL ? -PID->MAX_INTEGRAL : PID->integral);
    float I = PID->Ki * PID->integral;

    // 微分处理
    float D = PID->Kd * (PID->Err - PID->Last_Err);

    // 计算原始输出
    float desired_output = P + I + D;

    /* 加减速处理 */
    // 1. 计算允许的输出变化量
    float output_step = desired_output - PID->Output;

    // 2. 应用变化率限制
    if(output_step > PID->Max_Output_Step)
        desired_output = PID->Output + PID->Max_Output_Step;
    else if(output_step < -PID->Max_Output_Step)
        desired_output = PID->Output - PID->Max_Output_Step;

    /* 输出限幅处理 */
    // 正向限幅
    if(desired_output > PID->OutPut_Limit){
        desired_output = PID->OutPut_Limit;
        PID->integral = 0; // 抗积分饱和
    }
    // 负向限幅
    else if(desired_output < -PID->OutPut_Limit){
        desired_output = -PID->OutPut_Limit;
        PID->integral = 0;
    }

    // 更新状态
    PID->Output = desired_output;
    PID->Last_Err = PID->Err;

    return PID->Output;
}
