#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "main.h"
#include <stdbool.h>
// 步进电机地址定义
#define LIFT_MOTOR_ADDR    0x06    // 升降电机地址
#define YUNTAI_MOTOR_ADDR  0x05   // 云台电机地址

// 方向定义
#define DIR_CW  0x00    // 顺时针
#define DIR_CCW 0x01    // 逆时针

// 模式定义
#define MODE_RELATIVE 0x00    // 相对位置模式
#define MODE_ABSOLUTE 0x01    // 绝对位置模式

// 步进电机控制函数声明
void SendToStepperDriver(uint8_t* data, uint16_t len);
void Emm_V5_Origin_Set_O(uint8_t addr, bool svF);
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF);
void Motor_Init(void);
void Stepper_MovePosition(uint8_t addr, uint8_t dir, uint16_t speed,
                         uint8_t accel, uint32_t pulses, uint8_t mode);
void Stepper_Stop(uint8_t addr);
void Stepper_Enable(uint8_t addr, uint8_t enable);
void Stepper_SetZero(uint8_t addr);
void ControlYuntai( uint32_t pulses,uint8_t DIR,uint16_t vel,uint8_t accel);
// 机械臂控制函数
void ControlGripper(uint8_t angle);
void ControlGripperExtension(uint16_t position);
void ControlLift(uint16_t height,uint8_t DIR);

void ControlTurntable(uint8_t position);
void Tower_target_updata(float theta, float height,float radius,
                         uint16_t vel, uint8_t accel);
#endif /* __MOTOR_CONTROL_H */
