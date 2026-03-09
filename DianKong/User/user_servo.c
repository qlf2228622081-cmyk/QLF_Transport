#include "user_servo.h"
#include "main.h"

// 外部定时器句柄
extern TIM_HandleTypeDef htim3;  // 夹爪舵机
extern TIM_HandleTypeDef htim4;  // 滑轨和载物舵机
extern TIM_HandleTypeDef htim5;
// 舵机初始化
void Servo_Init(void) {
    // 启动PWM输出
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);  // 夹爪舵机PC6
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);  // 滑轨舵机PA1，180度向后，0度向前
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);  // 载物舵机PD12

    // 初始化舵机到中间位置
//    Servo_SetAngle(SERVO_JIAZHUA, 90);   // 夹爪中间位置
//    Servo_SetAngle(SERVO_HUAGUI, 90);    // 滑轨中间位置
//    Servo_SetAngle(SERVO_ZAIWU, 90);     // 载物中间位置
}

// 设置舵机角度 (0-180度)
void Servo_SetAngle(ServoType servo, uint16_t angle) {

    uint16_t pulse_width;
    switch(servo) {
            case SERVO_JIAZHUA:
            	 // 将角度转换为脉冲宽度
            	     pulse_width = 500 + (angle * 2000) / 180;
            	     Servo_SetPulseWidth(servo, pulse_width);
                break;

            case SERVO_HUAGUI:
            	// 将角度转换为脉冲宽度
            	     pulse_width = 500 + (angle * 2000) / 270;
            	     Servo_SetPulseWidth(servo, pulse_width);
                break;

            case SERVO_ZAIWU:
            	// 将角度转换为脉冲宽度
            	     pulse_width = 500 + (angle * 2000) / 270;
            	     Servo_SetPulseWidth(servo, pulse_width);
                break;


}
}
// 设置舵机脉冲宽度
void Servo_SetPulseWidth(ServoType servo, uint16_t pulse_width) {
    // 限制脉冲宽度范围
    if(pulse_width < SERVO_MIN_PULSE_WIDTH) pulse_width = SERVO_MIN_PULSE_WIDTH;
    if(pulse_width > SERVO_MAX_PULSE_WIDTH) pulse_width = SERVO_MAX_PULSE_WIDTH;

    switch(servo) {
        case SERVO_JIAZHUA:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse_width);
            break;

        case SERVO_HUAGUI:
            __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, pulse_width);
            break;

        case SERVO_ZAIWU:
            __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse_width);
            break;
    }
}

// 夹爪舵机专用控制
void Servo_SetJiazhuaAngle(uint16_t angle) {
    // 夹爪角度映射：30度(闭合) - 90度(半开) - 120度(全开)
    if(angle <= 30) {
        Servo_SetAngle(SERVO_JIAZHUA, 0);   // 闭合
    } else if(angle <= 90) {
        Servo_SetAngle(SERVO_JIAZHUA, 90);   // 半开
    } else {
        Servo_SetAngle(SERVO_JIAZHUA, 120);  // 全开
    }
}

// 滑轨舵机专用控制
void Servo_SetHuaguiAngle(uint16_t angle) {
    // 滑轨角度映射：0度(完全收回) - 180度(完全伸出)
    Servo_SetAngle(SERVO_HUAGUI, angle);
}

// 载物舵机专用控制
void Servo_SetZaiwuAngle(uint16_t angle) {
    // 载物舵机角度映射：0度(左) - 90度(中) - 180度(右)
    Servo_SetAngle(SERVO_ZAIWU, angle);

}
