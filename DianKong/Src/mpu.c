//#ifndef USER_MPU_C_
//#define USER_MPU_C_
//
//#include"mpu.h"
//#include"stdio.h"
//#include <string.h>
//
///* -------------------------- 全局变量 -------------------------- */
//HWT101_DataTypedef hwt101_data = {0.0f, 0.0f};  // 传感器数据
//static uint8_t gyro_z_raw[HWT101_REG_LEN] = {0}; // 角速度Z原始数据（低+高）
//static uint8_t yaw_raw[HWT101_REG_LEN] = {0};    // 偏航角原始数据（低+高）
//
///* -------------------------- NVIC中断配置 -------------------------- */
//static void HWT101_NVIC_Config(void) {
//    // 配置I2C1事件中断（数据传输相关）
//    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 2, 0);  // 抢占优先级2，子优先级0
//    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
//
//    // 配置I2C1错误中断（通信错误处理）
//    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 1, 0);  // 错误中断优先级更高（1>2）
//    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
//}
//
///* -------------------------- 初始化函数 -------------------------- */
//void HWT101_Init(void) {
//    HWT101_NVIC_Config();       // 配置中断优先级
//    HWT101_Read_GyroZ();        // 启动首次读取（先读角速度Z）
//    char *msg = "HWT101初始化完成";
//    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
//}
//uint8_t hwt101_read_flag = 1;
///* -------------------------- I2C读取函数 -------------------------- */
//// 中断模式读取角速度Z（从0x38开始读2字节：低+高）
//void HWT101_Read_GyroZ(void) {
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_IT(
//        &hi2c1,
//        HWT101_I2C_READ_ADDR,
//        HWT101_REG_GZ_LOW,      // 起始地址：角速度Z低字节（关键！）
//        I2C_MEMADD_SIZE_8BIT,
//        gyro_z_raw,
//        HWT101_REG_LEN
//    );
//    if (status != HAL_OK) {
//        HAL_UART_Transmit(&huart1, (uint8_t*)"角速度Z读取启动失败\r\n", 24, 100);
//    }
//}
//
//// 中断模式读取偏航角（从0x3E开始读2字节：低+高）
//void HWT101_Read_Yaw(void) {
//    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_IT(
//        &hi2c1,
//        HWT101_I2C_READ_ADDR,
//        HWT101_REG_YAW_LOW,     // 起始地址：偏航角低字节（关键！）
//        I2C_MEMADD_SIZE_8BIT,
//        yaw_raw,
//        HWT101_REG_LEN
//    );
//    if (status != HAL_OK) {
//        HAL_UART_Transmit(&huart1, (uint8_t*)"偏航角读取启动失败\r\n", 24, 100);
//    }
//}
//
///* -------------------------- 数据解析函数（严格按手册公式） -------------------------- */
//// 解析角速度Z：16位有符号数，公式 = (值 / 32768) * 2000 °/s
//void HWT101_Parse_GyroZ(void) {
//    int16_t gyro_z_val = (int16_t)(gyro_z_raw[1] << 8 | gyro_z_raw[0]);  // 高字节<<8 + 低字节
//    hwt101_data.gyro_z = (float)gyro_z_val / 32768.0f * 2000.0f;
//}
//
//// 解析偏航角：16位有符号数，公式 = (值 / 32768) * 180 °
//void HWT101_Parse_Yaw(void) {
//    int16_t yaw_val = (int16_t)(yaw_raw[1] << 8 | yaw_raw[0]);  // 高字节<<8 + 低字节
//    hwt101_data.yaw = (float)yaw_val / 32768.0f * 180.0f;
//}
//
///* -------------------------- 串口打印函数 -------------------------- */
//void HWT101_Print_Data(void) {
//    char buf[64];
//    sprintf(buf, "HWT101数据: 角速度Z=%.2f °/s, 偏航角=%.2f °\r\n", // @suppress("Float formatting support")
//            hwt101_data.gyro_z, hwt101_data.yaw);
//    HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), 100);
//}
//
///* -------------------------- I2C中断回调函数（核心逻辑） -------------------------- */
//// I2C内存读取完成回调（区分读取的是角速度还是偏航角）
//void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
//    if (hi2c->Instance == I2C1) {
//
//            HWT101_Parse_GyroZ();  // 解析角速度Z
//            HWT101_Read_Yaw();     // 启动偏航角读取
//            HWT101_Parse_Yaw();    // 解析偏航角
//            HWT101_Print_Data();   // 打印数据
//
//            HWT101_Read_GyroZ(); // 启动下一轮角速度读取
//    }
//}
//
//// I2C错误回调（通信失败时重置并重试）
//void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
//    if (hi2c->Instance == I2C1) {
//        HAL_UART_Transmit(&huart1, (uint8_t*)"I2C通信错误，重试...\r\n", 26, 100);
//        // 重置I2C总线
//        HAL_I2C_DeInit(hi2c);
//        HAL_I2C_Init(hi2c);
//        // 重新启动读取流程
//        HWT101_Read_GyroZ();
//    }
//}
//
//float HWT101_GetYaw_Deg(void)
//{
//    return hwt101_data.yaw;   // 已经在 10 Hz 中断里实时更新
//}
//
//
//#endif /* USER_MPU_C_ */
