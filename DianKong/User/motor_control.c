#include "motor_control.h"
#include "user_servo.h"
#include "string.h"
#include <stdbool.h>
#include <stdlib.h>
// 外部串口句柄
extern UART_HandleTypeDef huart5;  // 步进电机通信


#define PULSE_PER_DEG   3200.0f / 360.0f   // 步进电机：3200 脉冲 = 360°
#define R_MIN_MM        26                // 滑轨最小半径（mm）
#define R_MAX_MM        270               // 滑轨最大半径（mm）
#define H_MIN_MM        0                  // 升降最低高度（mm）
#define H_MAX_MM        2000               // 升降最高高度（mm）

/* 零漂/基准值（按你机械调好的实际值） -------------------------------*/
#define THETA_ZERO_PULSE 0L                // 云台 0° 对应脉冲数
#define R_ZERO_PULSE     1500              // 滑轨 0 mm 对应舵机脉宽（μs）
#define H_ZERO_PULSE     1500              // 升降 0 mm 对应舵机脉宽（μs）

/* 脉冲宽度→mm 系数（舵机 500~2500 μs 对应 0~最大行程） -------------*/
#define R_PULSE_PER_MM   2000.0f / (R_MAX_MM - R_MIN_MM)
#define H_PULSE_PER_MM   2000.0f / (H_MAX_MM - H_MIN_MM)
// 电机初始化
void Motor_Init(void) {
    // 初始化舵机
    Servo_Init();

    // 步进电机初始化（根据Emm42_V5.0文档）
    // 使能电机
    Stepper_Enable(LIFT_MOTOR_ADDR, 1);
    Stepper_Enable(YUNTAI_MOTOR_ADDR, 1);

    // 设置零点位置
//    Stepper_SetZero(LIFT_MOTOR_ADDR);
//    Stepper_SetZero(YUNTAI_MOTOR_ADDR);
}

// 位置模式相对位置控制（基于Emm42_V5.0文档6.3.1节）
void Stepper_MovePosition(uint8_t addr, uint8_t dir, uint16_t speed,
                         uint8_t accel, uint32_t pulses, uint8_t mode) {
    uint8_t command[13];

    // 构建命令（根据文档格式）
    command[0] = addr;                  // 地址
    command[1] = 0xFD;                 // 位置模式命令码
    command[2] = dir;                   // 方向
    command[3] = (speed >> 8) & 0xFF;  // 速度高字节
    command[4] = speed & 0xFF;         // 速度低字节
    command[5] = accel;                 // 加速度档位
    command[6] = (pulses >> 24) & 0xFF; // 脉冲数字节3
    command[7] = (pulses >> 16) & 0xFF; // 脉冲数字节2
    command[8] = (pulses >> 8) & 0xFF;  // 脉冲数字节1
    command[9] = pulses & 0xFF;        // 脉冲数字节0
    command[10] = mode;                 // 相对/绝对模式
    command[11] = 0x00;                 // 多机同步标志
    command[12] = 0x6B;                 // 校验字节

    // 发送命令到步进电机驱动器
    SendToStepperDriver(command, 13);
    Delay_ms(2);
}
void SendToStepperDriver(uint8_t* data, uint16_t len) {
    HAL_UART_Transmit(&huart5, data, len, 1000);
}
//arm封装
void Tower_target_updata(float theta_pluse, float height_pluse,float radius_theta,//云台脉冲(正数车尾转)，升降脉冲（正数向下），滑轨半径（角度越小半径越大）
                         uint16_t vel, uint8_t accel)//
{
    /* 1. 角度：先归到 0~360，再算脉冲 --------------------------*/
//    theta = fmodf(theta, 360.0f);
//    if (theta < 0) theta += 360.0f;

    //int32_t  theta_pulse = (int32_t)(theta * 100 + 0.5f);//确定脉冲
    uint8_t  dir         = (theta_pluse >= 0) ? 0 : 1;
    uint32_t abs_pulse   = (uint32_t)labs(theta_pluse);

    /* 2. 半径：限幅 → 脉宽 ------------------------------------*/
    if (radius_theta < R_MIN_MM) radius_theta = R_MIN_MM;
    if (radius_theta > R_MAX_MM) radius_theta = R_MAX_MM;
   // uint16_t r_pulse = (uint16_t)(R_ZERO_PULSE + (radius - R_MIN_MM) * R_PULSE_PER_MM);

    /* 3. 高度：限幅 → 脉宽 ------------------------------------*/
    //if (height_pluse < H_MIN_MM) height_pluse = H_MIN_MM;
    if (height_pluse > H_MAX_MM) height_pluse = H_MAX_MM;
    uint8_t h_dir   = (height_pluse >= 0) ? 1 : 0;

    /* 4. 一口气发出去 ----------------------------------------*/
    ControlYuntai(abs_pulse, dir, vel, accel);   // 云台旋转
    Servo_SetAngle(SERVO_HUAGUI,  radius_theta);      // 滑轨伸出
    ControlLift(height_pluse,h_dir);     // 升降高度
}
// 立即停止电机
void Stepper_Stop(uint8_t addr) {
    uint8_t command[4] = {addr, 0xFE, 0x98, 0x6B};
    SendToStepperDriver(command, 4);
}

// 电机使能控制
void Stepper_Enable(uint8_t addr, uint8_t enable) {
    uint8_t command[6] = {addr, 0xF3, 0xAB, enable, 0x00, 0x6B};
    SendToStepperDriver(command, 6);
}

// 设置当前位置为零点
void Stepper_SetZero(uint8_t addr) {
    uint8_t command[4] = {addr, 0x0A, 0x6D, 0x6B};
    SendToStepperDriver(command, 4);
}

// 机械臂控制函数
void ControlGripControlGripperper(uint8_t angle) {
    Servo_SetJiazhuaAngle(angle);
}

void ControlGripperExtension(uint16_t position) {
    // position: 0-800 映射到 0-180度
    uint16_t angle = (position * 180) / 800;
    Servo_SetHuaguiAngle(angle);
}

void ControlLift(uint16_t height,uint8_t DIR) {
    // 使用步进电机控制升降高度
    // 假设：1000脉冲 = 1cm高度
    Stepper_MovePosition(LIFT_MOTOR_ADDR, DIR, 2000, 1, height, MODE_ABSOLUTE);
}

void ControlYuntai( uint32_t pulses,uint8_t DIR,uint16_t vel,uint8_t accel) {
    // 使用步进电机控制云台旋转角度
   // 假设：3200脉冲 = 360度
  // uint32_t pulses = (angle * 3200) / 360;
    Stepper_MovePosition(YUNTAI_MOTOR_ADDR, DIR, vel,accel, pulses, MODE_ABSOLUTE);
}

void ControlTurntable(uint8_t position) {
    // 载物舵机控制转盘位置：0=左, 1=中, 2=右
    uint16_t angle;
    switch(position) {
        case 0: angle = 15; break;   // 左位置
        case 1: angle = 135; break;   // 中间位置
        case 2: angle =225; break;  // 右位置
        default: angle = 0; break;
    }
    Servo_SetZaiwuAngle(angle);
}
/**
  * @brief    设置单圈回零的零点位置
  * @param    addr  ：电机地址
  * @param    svF   ：是否存储标志，false为不存储，true为存储
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */

