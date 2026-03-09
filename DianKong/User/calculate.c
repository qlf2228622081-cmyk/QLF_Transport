///*
// * calculate.c
// *
// *  Created on: Oct 9, 2025
// *      Author: Lenovo
// */
#include "delay.h"
#include "calculate.h"
#include "motor.h"
#include <stdbool.h>
#include <math.h>
#include "pid.h"
#include "usart.h"
#include <stdint.h>
#include <stdio.h>
#include <math.h>   // 解决 fabsf、sin、cos 等问题
#include <stdio.h>  // 解决 printf 格式化问题
#include <stdlib.h>
#include "tim.h"
#include "m.h"
#include "tongxun.h"
#include "main.h"

//参数宏定义

#define PULSE_PER_REV           65535.0f     // 编码器单圈脉冲数
#define WHEEL_DIAMETER          80.0f    //轮子直径,单位：mm
#define D_X                     200.0f     //底盘Y轴上两轮中心的间距
#define D_Y                     260.0f     //底盘X轴上两轮中心的间距
#define WHEEL_CIRCUM     (3.14159f * WHEEL_DIAMETER)//周长

float r_x = D_X/2;
float r_y = D_Y/2;

//double pulse_per_meter = 0;
//float rx_plus_ry_cali = 0.3;
//double angular_correction_factor = 1.0;
//double linear_correction_factor = 1.0;
int X_target = 0,
	 Y_target = 0,
    Z_target = 0;

float XYVmax=0;
float ZVmax=0;
float XYVmin=0;
float ZVmin=0;

extern float d_X,d_Y;
extern uint8_t received_finished;
extern uint8_t received_mask;
extern volatile struct VISUAL_DATA VIS_RX;
extern uint8_t tongxun_ok ;
extern uint8_t Receive_data[16];
//static float g_target_x, g_target_y, g_target_omega;  // 本帧目标
static uint32_t g_pulse[4];
static uint8_t  g_dir[4];  // 4 轮脉冲

//float rcKpx	= 8, rcKpy = 8, rcKpz = 6;       //move函数Kp
float mKpx	= 1, mKpy = 1, mKpz = 11;     //move函数Kp
float vKpx	= 2, vKpy =2, vKpz = 2.4;    //视觉调整函数Kp
//float cvKpz	= 0.08;    //z轴调整函数Kp


int16_t in_id[4]={1,2,3,4};
int16_t in_dir[4];
int16_t in_acc=200;
int16_t in_vel[4];
int32_t plu[4];
int16_t a=1;//多机同步，1为启用
int16_t b=0;//
uint8_t clear = 0;
uint8_t near_pos = 0;
uint8_t delay_pos=0;
uint8_t in_pos = 0;      //就位指示
uint8_t v_in_pos = 1;    //视觉就位指示
uint8_t delay_visual=0;

double Speed[4]={0};
double SpeedTarget[4]={0};


extern float motor_encoder[4];
float encoder_step[4];          // 存储计算出的增量，用 float 方便后续物理计算
uint8_t encoder_sign=0;
 double x_local = 0.0;     // 世界坐标系 X (单位: mm)
 double y_local = 0.0;     // 世界坐标系 Y (单位: mm)
float  zangle = 0.0f;  // 当前偏航角 (单位: 度)
float devx=0;
float devy=0;
float devz=0;
float vx = 0,vy = 0,vz=0;
static uint16_t encoder_count_now[4];  // 存储本次串口读到的原始值 (0-65535)
static uint16_t encoder_count_last[4]; // 存储上次串口读到的原始值 (0-65535)

// 定义轮询变量，防止一次性发送四个指令导致串口堵塞
uint8_t motor_index = 0;


void numerical_limit(float* value, float max, float min , float dead_zone)
{
	if (*value > dead_zone)
		*value += min;
	else if (*value < -dead_zone)
	  *value -= min;
	if (*value > max)
		*value = max;
	else if (*value <- max)
	  *value = -max;

}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    // 判断是否是定时器 2 触发的（因为所有定时器溢出都会进这个回调）
    if (htim->Instance == TIM2)
    {//防追尾补丁


        // 1. 确定当前读取哪个电机 (地址 1~4)
        uint8_t addr = motor_index + 1;

        // 2. 定义一个临时的结构体用于传参（或者使用你定义的全局变量）

        // 3. 执行读取指令：地址 + 0x31 + 校验
        Emm_V5_Read_Sys_Params(addr, S_CPOS);
        //Delay_ms(10);
//          char *msg = "Pos_Test OK\r\n";
//          HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
        // 4. 轮询下一个电机
        motor_index++;
        if(motor_index >= 4) motor_index = 0;
    }
}
void Encoder_sent(void){


	        // 发送读取指令
	Emm_V5_Read_Sys_Params(1, S_CPOS);
	Emm_V5_Read_Sys_Params(2, S_CPOS);
	Emm_V5_Read_Sys_Params(3, S_CPOS);
	Emm_V5_Read_Sys_Params(4, S_CPOS);
	        // 延时等待响应（必须加，防止指令冲突）

//          char *msg = "Pos_Test OK\r\n";
//          HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
	  }

void Encoder_Get_Count(void)
{
	//Encoder_sent();
	 //while(!received_finished);
 //while(received_finished)
	//{


    for(uint8_t i = 0; i < 4; i++)
    {
    	if(clear==0){
    	encoder_count_last[i] = encoder_count_now[i];
    	encoder_count_now[i] = fabsf(motor_encoder[i]);
    	}
    	else
    	{
    		encoder_count_last[i]=0;
    		encoder_count_now[i]=0;
    		//encoder_step[i]=0;
    	}

        // 处理溢出的增量计算
        float diff = encoder_count_now[i] - encoder_count_last[i];
        if (diff > 32768.0f) diff -= 65536.0f;  // 反向越界处理
        else if (diff < -32768.0f) diff += 65536.0f; // 正向越界处理
        if(motor_encoder[i]<0){
        	encoder_step[i] = -diff;
        }
        else encoder_step[i] = diff;
   // }
        received_finished=0;
    }
    clear=0;
    classic_Pos_Calculate();
}

void classic_Pos_Calculate(void)
{
	//Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t s);
    float d1, d2, d3;
    float delta_x_local, delta_y_local;
    //float angle_rad;


    encoder_step[0] =-encoder_step[0];//左前
    encoder_step[3] =-encoder_step[3];//左后
    //d0 = (encoder_step[0] / PULSE_PER_REV) * WHEEL_CIRCUM;
    d1 = (encoder_step[1] / PULSE_PER_REV) * WHEEL_CIRCUM;
    d2 = (encoder_step[2] / PULSE_PER_REV) * WHEEL_CIRCUM;
    d3 = (encoder_step[3] / PULSE_PER_REV) * WHEEL_CIRCUM;



    delta_y_local = (d2-d1) / 2.0f;//Y为车身横向
    delta_x_local = (d2+d3) / 2.0f;//X为车身车头方向


    //angle_rad = zangle * M_PI / 180.0f;

    // 4. 坐标旋转变换：将局部坐标系位移投影到世界坐标系
    // 使用旋转矩阵：
//    float delta_X_world = delta_x_local * cos(angle_rad) + delta_y_local * sin(angle_rad);
//    float delta_Y_world = -delta_x_local * sin(angle_rad) + delta_y_local * cos(angle_rad);

    // 5. 累加到全局位置变量
    x_local += delta_x_local;
    y_local += delta_y_local;
//    //chassis_move(200, 0,0);
//    char buf[64];
//    int len = sprintf(buf, "x_local:%.2f y_local:%.2f Yaw:%.1f\r\n", (float)x_local, (float)y_local, zangle);
//    HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 10);
}

//底盘pid
void PID_Config_Init(void)
{
	Set_PID(&imu_pid, 1.007, 0.288700, 1.1605, 1, 60,10);
	Set_PID(&Pos_x_pid, -1.2257, 0.18870, 1.101, 1, 200,15);
	Set_PID(&Pos_y_pid, 2.2257, 0.18870, 0.987, 1, 200,15);
    HAL_UART_Receive_IT(&huart1, (void*)RxBuffer1, 12);
}

void Control_Loop(int x, int y,float z)
{
    // --- 1. 同步读取所有电机位置 ---
    // 连续发送4个读取指令，建议中间加极短延时确保总线不冲突
    // 或者使用驱动器的“多机同步读取”功能（如果支持）
    for(int i=1; i<=4; i++) {
        Emm_V5_Read_Sys_Params(i, S_CPOS);
    }

    // --- 2. 等待数据接收完成 (关键) ---
    // 你的 RxEventCallback 会置位 received_mask
    // 这里设置一个超时等待，防止死锁
//    uint32_t timeout = HAL_GetTick();
//    while(received_mask != 0x0F) {
//        if(HAL_GetTick() - timeout > 20) break; // 20ms超时就跳过
//    }

    // 如果没有收齐4个电机数据，不要计算，直接沿用上次的数据或报错
    //if(received_mask == 0x0F) {
        Encoder_Get_Count();
        IMU_Start_Read();
        IMU_Parse_Data();// 计算 x_local, y_local
        IMU_Print_Data();
        received_mask = 0;
        chassis_move(x, y,z);// 清除标志位
   // }

//    else {
//            // (可选) 可以在这里加个LED闪烁，表示当前这一帧数据丢包了
//             printf("Error: Packet Loss\r\n");
//        }

}

/*             位置闭环                 */
void chassis_move(int x, int y,float z)//传入目标位移角度
{
	  XYVmax=500;
		ZVmax=100;
		XYVmin=5;
		ZVmin=5;
	float v_tx;
	float v_ty;
	//float vx = 0,vy = 0,vz=0;
	devx=-x_local+x;
	devy=-y_local+y;
//	printf("devY = %.2f\r\n", devy);
//	printf("devX = %.2f\r\n", devx);
	//zangle=IMU_GetYaw();

	if (z * zangle < 0 && fabs(z) + fabs(zangle) > 180) // 跨 ±180°
	{
	    if (z > zangle)
	        devz = z - zangle - 360;
	    else
	        devz = z - zangle + 360;
	}
	else
	{
	    devz = z - zangle;
	}
	//printf("zangle = %.2f\r\n", zangle);
	//HWT101_Print_Data();
	//printf("devz = %.2f\r\n", devz);
	//devz=0;

	static float Speed[4] = {0};
	//IMU_Print_Data();
	v_ty=mKpy * devy;
	v_tx=mKpx * devx;
	numerical_limit(&v_ty, XYVmax, XYVmin, 5);
	numerical_limit(&v_tx, XYVmax, XYVmin, 5);
//	printf("vy1  = %.2f\r\n", vy1 );
//	printf("vx2  = %.2f\r\n", vx2);
//	vy2 =sin(zangle*3.141f/180) * mKpx * devx;//实际相减
//	vx1 =cos(zangle*3.141f/180) * mKpx * devx;
//	numerical_limit(&vy2, XYVmax, XYVmin, 5);
//	numerical_limit(&vx1, XYVmax, XYVmin, 5);

//	printf("vy2  = %.2f\r\n", vy2 );
//	printf("vx1  = %.2f\r\n", vx1);
	vz = mKpz * devz;
    numerical_limit(&vz, ZVmax, 0, 5);
//	v_tx=vx1+vx2;
//	v_ty=vy1-vy2;
//	printf("v_tx = %.2f\r\n", v_tx);
//	printf("v_ty = %.2f\r\n", v_ty);
	Speed[0] = (v_tx + v_ty + vz);//轮子转速，右前，2号
	Speed[1] = (v_tx - v_ty - vz);//左前3号
	Speed[2] = (v_tx + v_ty - vz);//左后1号
	Speed[3] = (v_tx - v_ty + vz);//右后4号
    for(uint8_t i=0;i<4;i++)       //速度提交
	  {
    	SpeedTarget[i]=(int)(Speed[i] * 0.5);
			//last_Speed[i]=Speed[i];
	  }
//	printf("Speed[0] = %.2f\r\n", Speed[0]);
//	printf("Speed[1] = %.2f\r\n", Speed[1]);
//	printf("Speed[2] = %.2f\r\n", Speed[2]);
//	printf("Speed[3] = %.2f\r\n", Speed[3]);
	 g_dir[0] =Speed[0]< 0 ? 0: 1;//右前
	// printf("v_w[0]=%.3f  g_dir[0]=%f\r\n",(float)SpeedTarget[0], (float)g_dir[0]);
	 g_dir[1] =Speed[1] < 0 ? 1 : 0;//左前
	 //printf("g_dir[1] = %d\r\n",g_dir[1]);
	 g_dir[2] =Speed[2] < 0 ? 1 : 0;//左后
	 //printf("g_dir[2] = %d\r\n",g_dir[2]);
     g_dir[3] =Speed[3] < 0 ? 0: 1;//右后
     //printf("g_dir[3] = %d\r\n",g_dir[3]);
     for(int i = 0; i < 4; i++){
    	 double temp = fabs(SpeedTarget[i]);
    	 // 核心技巧：先加 0.5，再强转，实现四舍五入
    	 in_vel[i] = (uint16_t)(temp + 0.5);
	    	//in_vel[i]=(uint16_t)fabs(SpeedTarget[i]);
	     	in_dir[i]=g_dir[i];
	     	//plu[i]=g_pulse[i];
	     	}
     __HAL_TIM_DISABLE(&htim2);

	// Delay_ms(1);
	 velocity(in_id,in_dir,in_vel,in_acc,a);
	 //pos(in_id,in_dir,in_vel,in_acc,plu,b,a);
	 Emm_V5_Synchronous_motion(0X00);
	 __HAL_TIM_ENABLE(&htim2);

	    if((devx<20&&devx>-20)&&(devy<20&&devy>-20)&&(devz<0.5&&devz>-0.5)){
				delay_pos++;
				in_pos = 1;
				//in_pos = 1;
			//__HAL_TIM_DISABLE(&htim2);
			//Delay_ms(10);
				motor_stop();
			Emm_V5_Synchronous_motion(0X00);
			//__HAL_TIM_ENABLE(&htim2);
	    }
			//printf("delay_pos = %d\r\n",delay_pos);
		}
/*底盘视觉微调函数（目标号，目标x，目标y，保持角度（物料盘使用陀螺仪角度））*/
void visual_pos_adj(uint8_t target,float x,float y,float z)
{
	XYVmax=80;
	ZVmax=35;
	XYVmin=3;
	ZVmin=2;

		//int Speed[4]={0};

		switch(target)    //目标坐标处理
		{
    case 1:  //物料盘
    	devx = -VIS_RX.tray_center_x + x;//目标减当前
    	devy= VIS_RX.tray_center_y - y;
        break;
    case 2:  //色环
    	devx = -VIS_RX.rgb_circle_x + x;
	      devy = VIS_RX.rgb_circle_y - y;
        break;
    case 3:  //码垛时色环
    	devx = -VIS_RX.rgb_circle_x + x;
	      devy = VIS_RX.rgb_circle_y - y;
        break;
		case 4:  //色环粗校准
		devx = -VIS_RX.rgb_circle_x + x;
	      devy = VIS_RX.rgb_circle_y - y;
        break;
	  }
			printf("devY = %.2f\r\n", devy);
			printf("devX = %.2f\r\n", devx);
		if (target>=2)
      devz = VIS_RX.rgb_circle_z - z;//目标减当前

		if ( VIS_RX.rgb_circle_z * z < 0 && fabs(VIS_RX.rgb_circle_z) + fabs(z) > 180) // 跨 ±180°
		{
		    if (VIS_RX.rgb_circle_z > z)
		        devz = VIS_RX.rgb_circle_z - z - 360;
		    else
		        devz = VIS_RX.rgb_circle_z - z + 360;
		}
		else
		{
		    devz = VIS_RX.rgb_circle_z - z;
		}


		float v_tx;
		float v_ty;
		float vz;
		v_ty = vKpy * devy;
		numerical_limit(&v_ty, XYVmax, XYVmin, 0);

		v_tx = vKpx * devx;
		numerical_limit(&v_tx, XYVmax, XYVmin, 0);

		vz = vKpz * devz;
        numerical_limit(&vz, ZVmax, 0, 0);

    	Speed[0] = (v_tx + v_ty + vz);//轮子转速，右前，2号
    	Speed[1] = (v_tx - v_ty - vz);//左前3号
    	Speed[2] = (v_tx + v_ty - vz);//左后1号
    	Speed[3] = (v_tx - v_ty + vz);//右后4号
        for(uint8_t i=0;i<4;i++)       //速度提交
    	  {
        	SpeedTarget[i]=(int)(Speed[i] * 0.5);
    			//last_Speed[i]=Speed[i];
    	  }
   	 g_dir[0] =Speed[0]< 0 ? 0: 1;//右前
   	// printf("v_w[0]=%.3f  g_dir[0]=%f\r\n",(float)SpeedTarget[0], (float)g_dir[0]);
   	 g_dir[1] =Speed[1] < 0 ? 1 : 0;//左前
   	 //printf("g_dir[1] = %d\r\n",g_dir[1]);
   	 g_dir[2] =Speed[2] < 0 ? 1 : 0;//左后
   	 //printf("g_dir[2] = %d\r\n",g_dir[2]);
        g_dir[3] =Speed[3] < 0 ? 0: 1;//右后
        //printf("g_dir[3] = %d\r\n",g_dir[3]);
        for(int i = 0; i < 4; i++){
   	    	in_vel[i]=(uint16_t)fabsf(SpeedTarget[i]);
   	     	in_dir[i]=g_dir[i];
   	     	//plu[i]=g_pulse[i];
   	     	}
   	// Delay_ms(1);
   	 velocity(in_id,in_dir,in_vel,in_acc,a);
   	 //pos(in_id,in_dir,in_vel,in_acc,plu,b,a);
   	 Emm_V5_Synchronous_motion(0X00);
		switch(target)    //目标坐标处理
		{
			case 1:  //物料盘
				if((devx<4&&devx>-4)&&(devy<4&&devy>-4)&&(devz<2&&devz>-2))
					delay_visual+=2;
				else
					delay_visual=0;
			break;
			case 2:  //色环
				if((devx<2&&devx>-2)&&(devy<2&&devy>-2)&&(devz<2&&devz>-2))
					delay_visual++;
				else
					delay_visual=0;
			break;
			case 3:  //码垛时色环
				if((devx<4&&devx>-4)&&(devy<4&&devy>-4)&&(devz<3&&devz>-3))
					delay_visual+=2;
				else
					delay_visual=0;
			break;
			case 4:  //色环粗校准
				if((devx<10&&devx>-10)&&(devy<10&&devy>-10)&&(devz<6&&devz>-6))
					delay_visual+=20;
				else
					delay_visual=0;
			break;
	  }

		if (delay_visual>200)
			{v_in_pos = 1;
			motor_stop();
			}
			}

/*                    开环位控                       */
void Move_Fixed_Distance(float dist_x, float dist_y, float angle_deg, float max_speed_rpm)
{
    // 1. 基础参数
    float angle_rad = angle_deg * (3.14159f / 180.0f); // 角度转弧度
    // 麦轮几何中心距 (r_x + r_y)
    float geometry_factor = r_x + r_y;

    // 2. 逆运动学解算：计算每个轮子需要走的【物理距离 (mm)】
    // 注意：这里的 target_w 是距离，不是速度！
    // 符号需根据你实际电机转向调整 (+/-)
    float dist_w[4];
    dist_w[0] = dist_x + dist_y + (geometry_factor * angle_rad); // 右前
    dist_w[1] = dist_x - dist_y - (geometry_factor * angle_rad); // 左前
    dist_w[2] = dist_x + dist_y - (geometry_factor * angle_rad); // 左后
    dist_w[3] = dist_x - dist_y + (geometry_factor * angle_rad); // 右后

    // 3. 计算脉冲数 & 提取最大距离用于归一化速度
    float max_dist_abs = 0.0f;
    for(int i=0; i<4; i++) {
        // 记录绝对值最大的那个轮子的距离，用于分配速度
        if(fabsf(dist_w[i]) > max_dist_abs) {
            max_dist_abs = fabsf(dist_w[i]);
        }

        // --- 核心修改：距离转脉冲 ---
        // 脉冲 = (目标距离 / 轮子周长) * 单圈脉冲数
        float revolutions = dist_w[i] / WHEEL_CIRCUM;
        g_pulse[i] = (uint32_t)fabsf(revolutions * 3200);

        // 确定方向
    }
    g_dir[0] = dist_w[0]< 0 ? 0: 1;//右前
	// printf("v_w[0]=%.3f  g_dir[0]=%d\r\n", v_w[0], g_dir[0]);
	 g_dir[1] =dist_w[1] < 0 ? 1 : 0;//左前
	// printf("g_dir[1] = %d\r\n",g_dir[1]);
	 g_dir[2] =dist_w[2] < 0 ? 1 : 0;//左后
	// printf("g_dir[2] = %d\r\n",g_dir[2]);
    g_dir[3] = dist_w[3] < 0 ? 0: 1;//右后
   // printf("g_dir[3] = %d\r\n",g_dir[3]);

    // 4. 速度分配 (非常重要！)
    // 为了保证4个轮子同时到达目标，距离短的轮子速度必须按比例减慢
    // 比例 = 该轮距离 / 最长轮距离
    if (max_dist_abs < 0.1f) max_dist_abs = 0.1f; // 防止除0

    for(int i=0; i<4; i++) {
        // 该轮速度 = 最大设定速度 * (该轮距离 / 最长距离)
        float target_rpm = max_speed_rpm * (fabsf(dist_w[i]) / max_dist_abs);

        // 速度下限保护（太慢驱动器可能不转）
        if(g_pulse[i] > 0 && target_rpm < 10.0f) target_rpm = 10.0f;

        in_vel[i] = (uint16_t)target_rpm;
        plu[i] = g_pulse[i];
        in_dir[i] = g_dir[i];
    }

    // 5. 打印调试信息
//    printf("Target X:%.1f Y:%.1f Ang:%.1f\r\n", dist_x, dist_y, angle_deg);
//    printf("M1: P=%lu V=%d | M2: P=%lu V=%d\r\n", plu[0], in_vel[0], plu[1], in_vel[1]);

    // 6. 执行电机控制
    //    在发送大量指令前，暂时关闭定时器，防止中断插入发送查询指令（定时器上锁）
    __HAL_TIM_DISABLE(&htim2);
   // Delay_ms(1);     //避免DMA可能还未完全搬运完

    //Delay_ms(1);
    // 这里调用你的位置控制函数
    pos(in_id, in_dir, in_vel, in_acc, plu, b, a);
    Emm_V5_Synchronous_motion(0X00);
    // 这里的 Delay 需要注意，如果 pos 函数是非阻塞的，
    // 你需要在这里等待运动完成，或者通过查询电机状态位来判断是否到位
    // 简单粗暴的延时估算： 时间 = 最长距离 / (最大速度 / 60 * 周长)
    // Delay_ms(...)
    __HAL_TIM_ENABLE(&htim2);
}


/*               底    盘   目   标   定   位                   */
void Chassis_Go_Pos(int x, int y, float z, uint16_t delay)
{

	  in_pos = 0;
	  x_local=0;
	  y_local=0;
	  motor_allclear(in_id);
  	//Chassis_target_updata(x, y, z);
//	  if (precise==1)
//	    while(near_pos == 0) {Control_Loop(x,y,z);}  //接近
//	  else
	    while(in_pos == 0) {
	    	Control_Loop(x,y,z);
	    }  //就位

		if (delay!=0)
			Delay_ms(delay);
}
void Chassis_Visual_Pos(uint8_t target, int x, int y,float z,uint16_t delay)    //底盘视觉定位
{

//	identify_posture(1500);  //识别姿态
    v_in_pos = 0;
	delay_visual=0;
	vsiual_data_inti();    //清除接收数据
	short target_data = 0;

	while(target_data==0)
	{
    switch(target)    //请求获取对应目标位置
		{
    case 1:  //物料盘
			  identify_material_tray();

		    target_data = VIS_RX.tray_center_x + VIS_RX.tray_center_y;
        break;
    case 2:  //色环
			  identify_color_rings();
//		 	   tongxun_ok = 1;
//
//		 	  NANO_Data_Unpack(Receive_data);
//
//		   		//清除本次数据，开启新接收
//		   	 memset(Receive_data, 0, sizeof(Receive_data));  // 传递数组名（即指针）
		    target_data = VIS_RX.rgb_circle_x + VIS_RX.rgb_circle_y;
		  //  printf("VIS_RX.rgb_circle_x = %%d\r\n",VIS_RX.rgb_circle_x);
        break;
    case 3:  //码垛时色环
			  stacking_positioning();
		    target_data = VIS_RX.rgb_circle_x + VIS_RX.rgb_circle_y;
        break;
		case 4:  //色环粗校准
			  identify_color_rings();
		    target_data = VIS_RX.rgb_circle_x + VIS_RX.rgb_circle_y;
        break;
	  }
		  Delay_ms(100);
	}
	    while(v_in_pos == 0) {
	    	visual_pos_adj(target,x,y,z);
	    }  //就位
//			while(1) {visual_pos_adj(target,x,y,z); osDelay(5);}  //就位
			visual_idle();    //空闲
			 //motor_stop();   //电机停转

		if (delay!=0)
		  Delay_ms(delay);
}
void Chassis_target_updata(int x, int y, int z)
{
  X_target = x;
	Y_target = y;
	Z_target = z;

	in_pos = 0;
	near_pos = 0;
	delay_pos = 0;
}
 //梯形加减速参数计算（核心算法）
void Trapezoidal_Calc(float target_rpm, float accel_time,uint8_t *accel_level) {

    // 2. 限制目标速度（避免超过驱动器上限）
    if (target_rpm > TRAP_MAX_RPM) target_rpm = TRAP_MAX_RPM;
    if (target_rpm < 10.0f) target_rpm = 10.0f; // 最低速度

    // 3. 计算加速度档位（Emm42公式：Δt = (256 - accel_level) × 50μs）
    if (accel_time <= 0) accel_time = TRAP_ACCEL_TIME; // 默认加速时间
    float delta_t = accel_time / target_rpm; // 每提升1RPM的时间(s)
    *accel_level = 256 - (uint8_t)(delta_t / (50e-6f)); // 反推档位

    // 限制加速度档位范围（避免过大冲击或过慢加速）
    if (*accel_level > TRAP_MAX_ACCEL) *accel_level = TRAP_MAX_ACCEL;
    if (*accel_level < TRAP_MIN_ACCEL) *accel_level = TRAP_MIN_ACCEL;
}
void motor_stop(){
	Emm_V5_Stop_Now(1,1);
	Delay_ms(10);
	Emm_V5_Stop_Now(2,1);
	Delay_ms(10);
	Emm_V5_Stop_Now(3,1);
	Delay_ms(10);
	Emm_V5_Stop_Now(4,1);
	Delay_ms(10);


}
void motor_en(int16_t* in_id,int16_t a){
	Emm_V5_En_Control(in_id[0],1, a);
	Emm_V5_En_Control(in_id[1],1, a);
	Emm_V5_En_Control(in_id[2],1, a);
	Emm_V5_En_Control(in_id[3],1, a);
	Emm_V5_En_Control(5,1, 0);
	Emm_V5_En_Control(6,1, 0);
}
void velocity(int16_t * in_id, int16_t * in_dir, int16_t * in_vel, int16_t in_acc, int16_t a){
	//Delay_ms(10);
	Emm_V5_Vel_Control(in_id[0],in_dir[0], in_vel[0], in_acc, a);
	//Delay_ms(15);
	Emm_V5_Vel_Control(in_id[1],in_dir[1], in_vel[1], in_acc, a);
	//Delay_ms(10);
	Emm_V5_Vel_Control(in_id[2],in_dir[2], in_vel[2], in_acc, a);
	//Delay_ms(10);
	Emm_V5_Vel_Control(in_id[3],in_dir[3], in_vel[3], in_acc, a);
   // Emm_V5_Synchronous_motion(0X00);
}
void pos(int16_t* in_id, int16_t* in_dir, int16_t* in_vel, int16_t in_acc, int32_t* plu, int16_t b, int16_t a){
	//Delay_ms(1);
	Emm_V5_Pos_Control(in_id[0], in_dir[0], in_vel[0], in_acc, plu[0], b, a);
	//Delay_ms(10);
	Emm_V5_Pos_Control(in_id[1], in_dir[1], in_vel[1], in_acc, plu[1], b, a);
	//Delay_ms(20);
	Emm_V5_Pos_Control(in_id[2], in_dir[2], in_vel[2], in_acc, plu[2], b, a);
	//Delay_ms(10);
	Emm_V5_Pos_Control(in_id[3], in_dir[3], in_vel[3], in_acc, plu[3], b, a);
	//Emm_V5_Synchronous_motion(0X00);
}
void motor_allclear(int16_t* in_id){
//	encoder_count_last[i]=0;
//	encoder_count_now[i]=0;
	clear=1;
	Emm_V5_Encoder_Clear(in_id[0]);
	Delay_ms(4);
	Emm_V5_Encoder_Clear(in_id[1]);
	Delay_ms(4);
	Emm_V5_Encoder_Clear(in_id[2]);
	Delay_ms(4);
	Emm_V5_Encoder_Clear(in_id[3]);
	Delay_ms(4);


}
