/*
 * arm_task.c
 *
 *  Created on: Jan 19, 2026
 *      Author: Lenovo
 */
#include "motor_control.h"
#include "arm_task.h"
#include "motor_control.h"
#include "main.h"
#include "user_servo.h"
#define center_x 360  //追踪中心X
#define center_y 252  //追踪中心Y

short d_radius = 0,
      d_theta = 0;
extern uint8_t tongxun_ok;
extern uint8_t Receive_data[16];
extern DMA_HandleTypeDef hdma_usart3_rx;
extern volatile struct VISUAL_DATA VIS_RX;
float XYVmax_visual=0;
float XYVmin_visual=0;
float vKpx_visual= 2, vKpy_visual =2;
double Speed_visual[4]={0};
double SpeedTarget_visual[4]={0};
static uint8_t  g_dir_visual[4];

int angle[3]={0};
static int i=0;
uint8_t t_in_pos = 1;
extern uint8_t delay_visual;
float d_X = 0,d_Y = 0;
void f_travel_limit(float* value, float max, float min)  //float范围限幅
{
	if (*value < min)
		*value = min;
	if (*value > max)
		*value = max;
}
void travel_limit(short* value, short max, short min)  //short范围限幅
{
	if (*value < min)
		*value = min;
	if (*value > max)
		*value = max;
}
//物料动态抓取
void grab_turntable_B(uint8_t color)     //物料台动态抓取
{
	//清除接收数据
	t_in_pos=0;
	delay_visual=0;

	Tower_target_updata(1620, 0,0,200,20);//上肢到达安全位置
	//Servo_SetAngle(SERVO_JIAZHUA, 35);//夹爪打开
	//Delay_ms(300);
	short target_data = 0;

	while(target_data == 0)  //建立通讯
	{
		identify_materials(color);
		switch (color)
		{
			case 1:
        target_data = VIS_RX.r_block_x + VIS_RX.r_block_y;
        //printf("target_data = %d\r\n",target_data);
				break;
			case 2:
        target_data = VIS_RX.g_block_x + VIS_RX.g_block_y;
				break;
			case 3:
        target_data = VIS_RX.b_block_x + VIS_RX.b_block_y;
				break;
		}
		//Delay_ms(50);
	}
	//buzzer_rings(50, 0, 1);

    while(t_in_pos==0)//每两秒执行一次跟踪，执行完成之后，退出这个循环
	{
    	tongxun_ok = 1;
   	  NANO_Data_Unpack(Receive_data);

     		//清除本次数据，开启新接收
     		   memset(Receive_data, 0, sizeof(Receive_data));  // 传递数组名（即指针）
     		  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Receive_data,sizeof(Receive_data));
     		  __HAL_DMA_DISABLE_IT(&hdma_usart3_rx,DMA_IT_HT);
    	track_materials(color);     //物料跟踪
		Delay_ms(20);
	}
	printf("111");

	//ControlLift(0,0);//下降待命
//    for(uint8_t i=0;i<200;i++)
//	{
//	  track_materials(color);     //物料跟踪，实时更新物料位置，同时小车移动
//	  //HAL_Delay(1);
//	}
      Servo_SetAngle(SERVO_JIAZHUA, 0);    //夹爪关闭夹取物料
      HAL_Delay(100);

	  Servo_SetAngle(SERVO_HUAGUI, 200);ControlLift(0,0);ControlYuntai( 0,0,0,0);//上肢目标位置更新
	  HAL_Delay(300);

}
void track_materials(uint8_t color)     //物料跟踪
{
	short d_block_x = 0;
	short d_block_y = 0;

	switch (color)
	{
		case 1:
		d_block_x = center_x - VIS_RX.r_block_x;
	  	d_block_y = -center_y + VIS_RX.r_block_y;
			break;
		case 2:
		d_block_x = center_x - VIS_RX.g_block_x;
		d_block_y = -center_y + VIS_RX.g_block_y;
			break;
		case 3:
		d_block_x = center_x - VIS_RX.b_block_x;
		d_block_y = -center_y + VIS_RX.b_block_y;
			break;
	}
	 // if(d_block_x + d_block_y == center_x + center_y)
			//return;
	  printf("%hd %hd\n",VIS_RX.r_block_x,VIS_RX.r_block_y);
	//将像素转换成小车位置实时更新
	 // d_radius += d_block_y * 0.04;
     // travel_limit(&d_radius, claw_r_max-2000, claw_r_min-2000);  //范围限幅

	  d_X = d_block_x*0.002;
     // f_travel_limit(&d_X, 130, -130);  //范围限幅

	  d_Y = d_block_y*0.003;
     // f_travel_limit(&d_Y, 60, -30);  //范围限幅
	  visual_pos(d_X,d_Y);
     //第一次判断物料保持不动循环
		//{
		if((d_block_x<10&&d_block_x>-10)&&(d_block_y<10&&d_block_y>-10)){
			//delay_visual++;
//		else
//			delay_visual=0;
	 //}
			//HAL_UART_AbortReceive(&huart3);
	 //第二次判断物料保持不动循环
		//if (delay_visual>70){
			visual_idle() ;
			 motor_stop();
			 HAL_Delay(100);
			 //Restart_DMA_Receive();
			t_in_pos = 1;


		}
		//}
		printf("t_in_pos = %d\r\n", t_in_pos);
}
void visual_pos(float devx,float devy)
{
	XYVmax_visual=80;
	XYVmin_visual=3;

		float v_tx;
		float v_ty;
		//float vz;
		v_ty = vKpy_visual * devy;
		numerical_limit(&v_ty, XYVmax_visual, XYVmin_visual, 0);

		v_tx = vKpx_visual * devx;
		numerical_limit(&v_tx, XYVmax_visual, XYVmin_visual, 0);
		printf("devY = %.2f\r\n", devy);
		printf("devX = %.2f\r\n", devx);

    	Speed_visual[0] = (v_tx + v_ty );//轮子转速，右前，2号
    	Speed_visual[1] = (v_tx - v_ty );//左前3号
    	Speed_visual[2] = (v_tx + v_ty );//左后1号
    	Speed_visual[3] = (v_tx - v_ty );//右后4号
        for(uint8_t i=0;i<4;i++)       //速度提交
    	  {
        	SpeedTarget_visual[i]=(int)(Speed_visual[i] * 0.5);
    			//last_Speed[i]=Speed[i];
    	  }
        	printf("SpeedTarget_visual[0] = %.2f\r\n", SpeedTarget_visual[0]);
        	printf("SpeedTarget_visual[1] = %.2f\r\n", SpeedTarget_visual[1]);
        	printf("SpeedTarget_visual[2] = %.2f\r\n", SpeedTarget_visual[2]);
        	printf("SpeedTarget_visual[3] = %.2f\r\n", SpeedTarget_visual[3]);
        g_dir_visual[0] =Speed_visual[0]< 0 ? 0: 1;//右前
   	// printf("v_w[0]=%.3f  g_dir[0]=%f\r\n",(float)SpeedTarget[0], (float)g_dir[0]);
        g_dir_visual[1] =Speed_visual[1] < 0 ? 1 : 0;//左前
   	 //printf("g_dir[1] = %d\r\n",g_dir[1]);
        g_dir_visual[2] =Speed_visual[2] < 0 ? 1 : 0;//左后
   	 //printf("g_dir[2] = %d\r\n",g_dir[2]);
        g_dir_visual[3] =Speed_visual[3] < 0 ? 0: 1;//右后
        //printf("g_dir[3] = %d\r\n",g_dir[3]);
        for(int i = 0; i < 4; i++){
   	    	in_vel[i]=(uint16_t)fabsf(SpeedTarget_visual[i]);
   	     	in_dir[i]=g_dir_visual[i];
   	     	//plu[i]=g_pulse[i];
   	     	}
   	// Delay_ms(1);
   	 velocity(in_id,in_dir,in_vel,in_acc,a);
   	 //pos(in_id,in_dir,in_vel,in_acc,plu,b,a);
   	 Emm_V5_Synchronous_motion(0X00);
}
void put_materials_ground(uint8_t color, uint16_t stack)     //地面放物料
{
	short theta = 0;
	short radius = 1500;
	stack = stack == 0 ? 0 : 700 + 500;
	short delay = 1500;
  switch (color)
	{
	  case 1:
			theta = -2262;
		  radius = 2005;
		  delay = 500;
		  break;
		case 2:
			theta = -1800;
		  radius = 1350;
		  delay = 650;
		  break;
		case 3:
			theta = -1330;
		  radius = 1980;
		  delay = 800;
		  break;
	}
    Tower_target_updata(1550, 2000, theta,0, 0);//下降到高层,预备摆放
	HAL_Delay(delay);
	Tower_target_updata(radius, 800+stack, theta,0, 0);//粗调，伸到目标半径及角度，若是高层，则不变，若是底层，则下降至底层安全区
	stack = stack != 1200 ? 0 : 700;//确定高度
	HAL_Delay(400);
	Tower_target_updata(radius, 530+stack, theta,0, 0);//进一步细调，下降至目标位置
	HAL_Delay(400);
	Servo_SetAngle(SERVO_JIAZHUA, 35);    //夹爪打开
	HAL_Delay(50);
	Tower_target_updata(1500, 1500, theta,0, 0);//上升到安全高度
	HAL_Delay(400);
	Tower_target_updata(1500, 1900, -2700,0, 0);//回到原来
	HAL_Delay(delay-500);
}
void grab_materials_ground(uint8_t color, uint8_t first)     //地面抓物料,颜色/双层or单层
{
	short theta = 0;
	short radius = 1500;
	short delay = 1100;
  switch (color)
	{
	  case 1:
			theta = -2258;
		  radius = 2010;
		  delay = 1050;
		  break;
		case 2:
			theta = -1800;
		  radius = 1350;
		  delay = 800;
		  break;
		case 3:
			theta = -1330;
		  radius = 1989;
		  delay = 750;
		  break;
	}
	if (color==2) Tower_target_updata(radius, 1500, theta,0,0);  else Tower_target_updata(radius, 1200, theta,0,0);
	Servo_SetAngle(SERVO_JIAZHUA, 35);    //夹爪打开
	if (first==1) HAL_Delay(1800-delay);  else HAL_Delay(delay);
	Tower_target_updata(radius, 530, theta,0,0);
	if (color==2) HAL_Delay(400);  else HAL_Delay(300);
	Servo_SetAngle(SERVO_JIAZHUA, 35);   //夹爪关闭
    HAL_Delay(100);
	Tower_target_updata(radius, 1600, theta,0,0);
	HAL_Delay(600);
	Tower_target_updata(1500, 1900, -900,0,0);
	HAL_Delay(100*(4-color));
}

void put_materials_car(uint8_t color){//小车放物料

	Tower_target_updata(0, 1500, 0,0,0);//准备抓物料
	if(i==0){
		Servo_SetAngle(SERVO_ZAIWU, 15);
	}else if(i==1){
		Servo_SetAngle(SERVO_ZAIWU, 135);
	}else if(i==2){
		Servo_SetAngle(SERVO_ZAIWU, 255);
	}//载物转回来
	angle[i]=color ;
	i++;
}
void grab_materials_car(uint8_t color){//小车抓物料
	Tower_target_updata(0, 1500, 0,0,0);//准备抓物料
	if(color ==angle[0]){
		Servo_SetAngle(SERVO_ZAIWU, 15);
	}else if(color ==angle[1]){
		Servo_SetAngle(SERVO_ZAIWU, 135);
	}else if(color ==angle[2]){
		Servo_SetAngle(SERVO_ZAIWU, 255);
	}//载物转回来
}
void Restart_DMA_Receive(void)
{
    // 1. (可选) 确保之前的接收已经被终止，重置状态
    // 如果你是在回调函数里重启，这一步通常不需要；
    // 如果是手动逻辑重启，建议先 Abort 一下防止状态错乱。
    // HAL_UART_AbortReceive(&huart1);
	  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Receive_data, sizeof(Receive_data));
	   __HAL_DMA_DISABLE_IT(&hdma_usart3_rx,DMA_IT_HT);
    // 2. 【关键】清除可能存在的错误标志（ORE, NE, FE, PE）
    // 这一步能救命！防止因期间有干扰数据导致串口锁死
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    __HAL_UART_CLEAR_NEFLAG(&huart3);  // 清除噪声错误
    __HAL_UART_CLEAR_FEFLAG(&huart3);  // 清除帧错误
    __HAL_UART_CLEAR_PEFLAG(&huart3);  // 清除校验错误

    // 3. 重新开启接收 (以新版函数为例)
//    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, RxBuffer, 100) != HAL_OK)
//    {
//        // 如果这里进来了，说明重启失败，可能需要 Error_Handler();
//        // 常见原因是串口正忙，或者参数错误
//    }
}
