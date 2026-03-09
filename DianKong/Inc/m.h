/*
 * m.h
 *
 *  Created on: 2026年1月26日
 *      Author: huang
 */

#ifndef INC_M_H_
#define INC_M_H_

#include "stdint.h"
#include "stm32f4xx_hal.h"

/* -------------------------- 硬件参数定义 -------------------------- */
// IMU 默认I2C地址 (7位地址 0x50, HAL库需左移一位)
#define IMU_I2C_ADDR        (0x50 << 1)

// 寄存器地址 (根据维特协议，角度数据从0x3D开始)
// 顺序: RollL(0x3D), RollH(0x3E), PitchL(0x3F), PitchH(0x40), YawL(0x41), YawH(0x42)
#define IMU_REG_ANGLE_START 0x3D
#define IMU_REG_LEN         6     // 一次读取6个字节 (Roll, Pitch, Yaw 各2字节)

/* -------------------------- 数据结构体 -------------------------- */
typedef struct {
    float Roll;    // 翻滚角 (X轴) 单位：°
    float Pitch;   // 俯仰角 (Y轴) 单位：°
    float Yaw;     // 偏航角 (Z轴) 单位：°
} IMU_DataTypedef;

/* -------------------------- 外部声明 -------------------------- */
extern I2C_HandleTypeDef hi2c1;       // I2C1句柄
extern UART_HandleTypeDef huart1;     // 串口1句柄 (用于打印)
extern IMU_DataTypedef imu_data;      // 对外使用的角度数据

/* -------------------------- 函数声明 -------------------------- */
void IMU_Init(void);                  // 初始化
void IMU_Start_Read(void);            // 启动中断读取
void IMU_Parse_Data(void);            // 解析数据
float IMU_GetYaw(void);               // 获取Yaw角接口
void IMU_Print_Data(void);
#endif /* INC_M_H_ */
