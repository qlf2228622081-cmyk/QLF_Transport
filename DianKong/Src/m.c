#include <stdio.h>
#include <string.h>
#include"m.h"
#include "delay.h"
extern float  zangle;
/* -------------------------- 全局变量 -------------------------- */
IMU_DataTypedef imu_data = {0.0f, 0.0f, 0.0f};  // 解析后的角度数据
static uint8_t imu_raw_buf[IMU_REG_LEN] = {0};  // I2C原始接收缓冲区 (6字节)

/* -------------------------- NVIC中断配置 -------------------------- */
// 保持您原有的中断优先级配置风格
//static void IMU_NVIC_Config(void) {
//    // 配置I2C1事件中断（传输完成会进这里）
//    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 2, 0);
//    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
//
////    // 配置I2C1错误中断（掉线或噪声干扰会进这里）
////    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 1, 0);
////    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
//}

/* -------------------------- 初始化函数 -------------------------- */
void IMU_Init(void) {
    //IMU_NVIC_Config();       // 1. 配置中断
    //IMU_Start_Read();        // 2. 启动首次读取
   // Delay_ms(2000);
//    char *msg = "IMU Init OK\r\n";
//    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
}

/* -------------------------- I2C读取函数 -------------------------- */
// 中断模式读取6个字节 (Roll, Pitch, Yaw)
void IMU_Start_Read(void) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_IT(
        &hi2c1,
        IMU_I2C_ADDR,
        IMU_REG_ANGLE_START,    // 起始地址 0x3D
        I2C_MEMADD_SIZE_8BIT,
        imu_raw_buf,
        IMU_REG_LEN             // 读取长度 6字节
    );

    if (status != HAL_OK) {
        // 如果启动失败，可能是总线忙，打印调试信息
         HAL_UART_Transmit(&huart1, (uint8_t*)"Read Start Fail\r\n", 17, 100);
    }
}

/* -------------------------- 数据解析函数 -------------------------- */
// 严格按照 (High<<8|Low)/32768*180 公式解析
void IMU_Parse_Data(void) {
    // 1. 拼接数据 (注意：低位在前 raw[0], 高位在后 raw[1])
    //int16_t raw_roll  = (int16_t)((imu_raw_buf[1] << 8) | imu_raw_buf[0]);
    //int16_t raw_pitch = (int16_t)((imu_raw_buf[3] << 8) | imu_raw_buf[2]);
    int16_t raw_yaw   = (int16_t)((imu_raw_buf[5] << 8) | imu_raw_buf[4]);

    // 2. 转换为角度 (浮点数)
    //imu_data.Roll  = (float)raw_roll  / 32768.0f * 180.0f;
    //imu_data.Pitch = (float)raw_pitch / 32768.0f * 180.0f;
    imu_data.Yaw   = (float)raw_yaw   / 32768.0f * 180.0f;
    zangle=imu_data.Yaw;
}

/* -------------------------- 串口打印辅助 -------------------------- */
void IMU_Print_Data(void) {
    char buf[128];
    // 打印三个角度
    sprintf(buf, "Y:%.2f\r\n",imu_data.Yaw);
    HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
}

/* -------------------------- I2C中断回调函数 (核心逻辑) -------------------------- */
// 当I2C读取完成(6字节都收到了)会调用此函数
//void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
//    if (hi2c->Instance == I2C1) {
//        // 1. 解析刚刚读到的数据
//        IMU_Parse_Data();
//
//        // 2. 打印数据 (调试用，实际高速运行时建议注释掉以节省时间)
//        IMU_Print_Data();
//
//        // 3. 再次启动读取，形成无限循环 (类似于While(1)的效果，但是是非阻塞的)
//        IMU_Start_Read();
//    }
//}

// I2C错误回调 (处理掉线、强磁干扰导致的I2C死锁)
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance == I2C1) {
        HAL_UART_Transmit(&huart1, (uint8_t*)"I2C Error, Resetting...\r\n", 25, 100);

        // 1. 复位I2C外设
        HAL_I2C_DeInit(hi2c);

        // 2. 稍微延时 (在中断里延时是不好的习惯，但为了复位硬件这里不得不做一点点)
        // 更好的做法是用标志位在主循环复位，这里模仿您的代码直接复位
        for(volatile int i=0; i<10000; i++);

        HAL_I2C_Init(hi2c);

        // 3. 重新启动读取链条
        IMU_Start_Read();
    }
}

/* -------------------------- 用户接口 -------------------------- */
float IMU_GetYaw(void)
{
    return imu_data.Yaw;
}
