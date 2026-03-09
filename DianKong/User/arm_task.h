/*
 * arm_task.h
 *
 *  Created on: Jan 19, 2026
 *      Author: Lenovo
 */

#ifndef GAME_ARM_TASK_H_
#define GAME_ARM_TASK_H_
extern  uint8_t t_in_pos;
void grab_turntable_B(uint8_t color) ;
void track_materials(uint8_t color);
void grab_materials_car(uint8_t color);
void put_materials_car(uint8_t color);
void grab_materials_ground(uint8_t color, uint8_t first) ;
void put_materials_ground(uint8_t color, uint16_t stack);
void f_travel_limit(float* value, float max, float min);
void Restart_DMA_Receive(void);
void visual_pos(float devx,float devy);
#define claw_r_max 2800  //夹爪中心到转轴最大距离
#define claw_r_min 1200  //夹爪中心到转轴最小距离

#endif /* GAME_ARM_TASK_H_ */
