#ifndef __USER_SERVO_H
#define __USER_SERVO_H

#include "main.h"
#include "stm32f4xx_hal.h"

// 舵机类型定义
typedef enum {
    SERVO_JIAZHUA = 0,    // 夹爪舵机 - TIM3_CH1
    SERVO_HUAGUI = 1,     // 滑轨舵机 - TIM4_CH1
    SERVO_ZAIWU = 2       // 载物舵机 - TIM4_CH2
} ServoType;

// 舵机角度范围定义（基于您的PWM配置）
#define SERVO_MIN_PULSE_WIDTH  500   // 最小脉冲宽度0.5ms
#define SERVO_MAX_PULSE_WIDTH  2500   // 最大脉冲宽度2.5ms
#define SERVO_PWM_PERIOD       20000  // PWM周期20ms (50Hz)

// 舵机角度映射函数声明
void Servo_Init(void);
void Servo_SetAngle(ServoType servo, uint16_t angle);
void Servo_SetPulseWidth(ServoType servo, uint16_t pulse_width);

// 具体舵机角度定义
void Servo_SetJiazhuaAngle(uint16_t angle);      // 夹爪舵机角度控制
void Servo_SetHuaguiAngle(uint16_t angle);       // 滑轨舵机角度控制
void Servo_SetZaiwuAngle(uint16_t angle);        // 载物舵机角度控制

#endif /* __USER_SERVO_H */
