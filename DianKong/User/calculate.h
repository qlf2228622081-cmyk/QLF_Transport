/*
 * calculate.h
 *
 *  Created on: Oct 9, 2025
 *      Author: Lenovo
 */
#include <stdbool.h>
#include <stdint.h>
#ifndef USER_CALCULATE_H_
#define USER_CALCULATE_H_

#define TRAP_DEFAULT_RPM 300.0f   // 默认目标速度(RPM)
#define TRAP_ACCEL_TIME  1.0f     // 默认加速时间(s)
#define TRAP_MAX_RPM     2000.0f  // 最大速度限制
#define TRAP_MIN_ACCEL   50       // 最小加速度档位(0~255)
#define TRAP_MAX_ACCEL   200      // 最大加速度档位(避免冲击)



#define SCALE_OMEGA 1000
void motor_stop();
void visual_pos_adj(uint8_t target,float x,float y,float z);
void Chassis_Visual_Pos(uint8_t target, int x, int y,float z,uint16_t delay);
void Control_Loop(int x, int y,float z);
void Chassis_Go_Pos(int x, int y, float z,uint16_t delay);
void PID_Config_Init(void);
void Encoder_sent(void);
void motor_allclear(int16_t* in_id);
void Move_Fixed_Distance(float dist_x, float dist_y, float angle_deg, float max_speed_rpm);
void Encoder_Get_Count(void);
void chassis_move(int x, int y,float omega);
void pos(int16_t* in_id, int16_t* in_dir, int16_t* in_vel, int16_t in_acc, int32_t* plu, int16_t b, int16_t a);
void motor_en(int16_t* in_id,int16_t a);
void velocity(int16_t * in_id, int16_t * in_dir, int16_t * in_vel, int16_t in_acc, int16_t a);
void motor_en(int16_t* in_id,int16_t a);
void classic_Pos_Calculate(void);
void Trapezoidal_Calc(float target_rpm, float accel_time,uint8_t *accel_level);
void numerical_limit(float* value, float max, float min , float dead_zone);
void Chassis_target_updata(int x, int y, int z);
void get_pid_output_vx(float x);
void get_pid_output_vy(float y);
void get_pid_output_vz(float z);
extern int16_t in_id[4];
extern int16_t in_dir[4];
extern int16_t in_acc;
extern int16_t in_vel[4];
extern int32_t plu[4];
extern int16_t a;//多机同步，1为启用
extern int16_t b;//


#endif /* USER_CALCULATE_H_ */
