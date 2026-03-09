//#ifndef USER_MPU_H_
//#define USER_MPU_H_
//
//#include "stdint.h"
//#include "stm32f4xx_hal.h"
//
///* -------------------------- 硬件参数定义（严格按手册） -------------------------- */
//// HWT101默认I2C地址（7位，手册IICADDR寄存器默认0x50）
//#define HWT101_I2C_ADDR       0x50
//// I2C读取地址（7位地址左移1位 + 读标志位1）
//#define HWT101_I2C_READ_ADDR  ((HWT101_I2C_ADDR << 1) | 0x01)
//extern uint8_t hwt101_read_flag;
//// 寄存器地址（手册寄存器表）
//#define HWT101_REG_GZ_LOW     0x38  // 角速度Z低字节（必须先读低字节）
//#define HWT101_REG_GZ_HIGH    0x39  // 角速度Z高字节
//#define HWT101_REG_YAW_LOW    0x3F  // 偏航角低字节（必须先读低字节）
//#define HWT101_REG_YAW_HIGH   0x3E  // 偏航角高字节
//#define HWT101_REG_LEN        2     // 每个参数占2字节（低+高）
//
///* -------------------------- 数据结构体 -------------------------- */
//typedef struct {
//    float gyro_z;  // 角速度Z（单位：°/s）
//    float yaw;     // 偏航角（单位：°）
//} HWT101_DataTypedef;
//
///* -------------------------- 外部声明 -------------------------- */
//extern I2C_HandleTypeDef hi2c1;       // I2C1句柄（CubeMX生成）
//extern UART_HandleTypeDef huart1;     // 串口1句柄（CubeMX生成）
//extern HWT101_DataTypedef hwt101_data;// 传感器数据
//
///* -------------------------- 函数声明 -------------------------- */
//void HWT101_Init(void);               // 初始化（配置中断+启动首次读取）
//void HWT101_Read_GyroZ(void);         // 中断读取角速度Z
//void HWT101_Read_Yaw(void);           // 中断读取偏航角
//void HWT101_Parse_GyroZ(void);        // 解析角速度Z
//void HWT101_Parse_Yaw(void);          // 解析偏航角
//void HWT101_Print_Data(void);         // 串口打印数据
///* 对外只给角度（°，0-360°），实时更新 */
//float HWT101_GetYaw_Deg(void);
//
//
//#endif /* USER_MPU_H_ */
