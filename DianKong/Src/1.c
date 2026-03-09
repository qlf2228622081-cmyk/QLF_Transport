///*
// * 1.c
// *
// *  Created on: 2026年1月25日
// *      Author: huang
// */
//
//
//
///*
// * arm_task.c
// *
// *  Created on: Jan 19, 2026
// *      Author: Lenovo
// */
//#include "motor_control.h"
//#include "arm_task.h"
//#include "motor_control.h"
//#include "main.h"
//#define center_x 320  //追踪中心X
//#define center_y 230  //追踪中心Y
//
//short d_radius = 0,
//      d_theta = 0;
//int angle[3]={0};
//static int i=0;
//uint8_t t_in_pos = 1;
//uint8_t delay_visual=0;
//float d_X = 0,d_Y = 0;
//void f_travel_limit(float* value, float max, float min)  //float范围限幅
//{
//	if (*value < min)
//		*value = min;
//	if (*value > max)
//		*value = max;
//}
////物料动态抓取
//void grab_turntable_B()     //物料台动态抓取
//{
//	//清除接收数据
//	t_in_pos=0;
//	delay_visual=0;
//
//	Servo_SetAngle(SERVO_HUAGUI, 200);ControlLift(0,0);ControlYuntai( 0,0,0,0);//上肢到达安全位置
//	Servo_SetAngle(SERVO_JIAZHUA, 35);//夹爪打开
//	HAL_Delay(300);
//	short target_data = 0;
//
//	while(target_data == 0)  //建立通讯
//	{
//		//视觉识别颜色
//		target_data = dx + dy;
//		HAL_Delay(50);
//	}
//	//buzzer_rings(50, 0, 1);
//
//    while(t_in_pos==0)//每两秒执行一次跟踪，执行完成之后，退出这个循环
//	{
//    	track_materials();     //物料跟踪
//		HAL_Delay(2);
//	}
//
//	ControlLift(0,0);//下降待命
//    for(uint8_t i=0;i<200;i++)
//	{
//	  track_materials();     //物料跟踪，实时更新物料位置，同时小车移动
//	  HAL_Delay(1);
//	}
//      Servo_SetAngle(SERVO_JIAZHUA, 0);    //夹爪关闭夹取物料
//      HAL_Delay(100);
//
//	  Servo_SetAngle(SERVO_HUAGUI, 200);ControlLift(0,0);ControlYuntai( 0,0,0,0);//上肢目标位置更新
//	  HAL_Delay(300);
//
//}
//void track_materials()     //物料跟踪
//{
//	short d_block_x = 0;
//	short d_block_y = 0;
//
//		d_block_x = center_x - dx;
//	  	d_block_y = center_y - dy;
//
//	  if(d_block_x + d_block_y == center_x + center_y)
//			return;
//	//将像素转换成小车位置实时更新
//	  d_radius += d_block_y * 0.04;
//      travel_limit(&d_radius, claw_r_max-2000, claw_r_min-2000);  //范围限幅
//
//	  d_X += d_block_x*0.002;
//      f_travel_limit(&d_X, 130, -130);  //范围限幅
//
//	  d_Y -= d_block_y*0.003;
//      f_travel_limit(&d_Y, 60, -30);  //范围限幅
//
//     //第一次判断物料保持不动循环
//		{
//		if((d_block_x<22&&d_block_x>-22)&&(d_block_y<22&&d_block_y>-13))
//			delay_visual++;
//		else
//			delay_visual=0;
//	 }
//	 //第二次判断物料保持不动循环
//		if (delay_visual>70)
//			t_in_pos = 1;
//}
//void put_materials_ground(uint8_t color, uint16_t stack)     //地面放物料
//{
//	short theta = 0;
//	short radius = 1500;
//	stack = stack == 0 ? 0 : 700 + 500;
//	short delay = 1500;
//  switch (color)
//	{
//	  case 1:
//			theta = -2262;
//		  radius = 2005;
//		  delay = 500;
//		  break;
//		case 2:
//			theta = -1800;
//		  radius = 1350;
//		  delay = 650;
//		  break;
//		case 3:
//			theta = -1330;
//		  radius = 1980;
//		  delay = 800;
//		  break;
//	}
//    Tower_target_updata(1550, 2000, theta,0, 0);//下降到高层,预备摆放
//	HAL_Delay(delay);
//	Tower_target_updata(radius, 800+stack, theta,0, 0);//粗调，伸到目标半径及角度，若是高层，则不变，若是底层，则下降至底层安全区
//	stack = stack != 1200 ? 0 : 700;//确定高度
//	HAL_Delay(400);
//	Tower_target_updata(radius, 530+stack, theta,0, 0);//进一步细调，下降至目标位置
//	HAL_Delay(400);
//	Servo_SetAngle(SERVO_JIAZHUA, 35);    //夹爪打开
//	HAL_Delay(50);
//	Tower_target_updata(1500, 1500, theta,0, 0);//上升到安全高度
//	HAL_Delay(400);
//	Tower_target_updata(1500, 1900, -2700,0, 0);//回到原来
//	HAL_Delay(delay-500);
//}
//void grab_materials_ground(uint8_t color, uint8_t first)     //地面抓物料
//{
//	short theta = 0;
//	short radius = 1500;
//	short delay = 1100;
//  switch (color)
//	{
//	  case 1:
//			theta = -2258;
//		  radius = 2010;
//		  delay = 1050;
//		  break;
//		case 2:
//			theta = -1800;
//		  radius = 1350;
//		  delay = 800;
//		  break;
//		case 3:
//			theta = -1330;
//		  radius = 1989;
//		  delay = 750;
//		  break;
//	}
//	if (color==2) Tower_target_updata(radius, 1500, theta,0,0);  else Tower_target_updata(radius, 1200, theta,0,0);
//	Servo_SetAngle(SERVO_JIAZHUA, 35);    //夹爪打开
//	if (first==1) HAL_Delay(1800-delay);  else HAL_Delay(delay);
//	Tower_target_updata(radius, 530, theta,0,0);
//	if (color==2) HAL_Delay(400);  else HAL_Delay(300);
//	Servo_SetAngle(SERVO_JIAZHUA, 35);   //夹爪关闭
//    HAL_Delay(100);
//	Tower_target_updata(radius, 1600, theta,0,0);
//	HAL_Delay(600);
//	Tower_target_updata(1500, 1900, -900,0,0);
//	HAL_Delay(100*(4-color));
//}
//
//void put_materials_car(){//小车放物料
//
//	Tower_target_updata(0, 1500, 0,0,0);//准备抓物料
//	if(i==0){
//		Servo_SetAngle(SERVO_ZAIWU, 15);
//	}else if(i==1){
//		Servo_SetAngle(SERVO_ZAIWU, 135);
//	}else if(i==2){
//		Servo_SetAngle(SERVO_ZAIWU, 255);
//	}//载物转回来
//	angle[i]=color_num ;
//	i++;
//}
//void grab_materials_car(){//小车抓物料
//	Tower_target_updata(0, 1500, 0,0,0);//准备抓物料
//	if(color_num ==angle[0]){
//		Servo_SetAngle(SERVO_ZAIWU, 15);
//	}else if(color_num ==angle[1]){
//		Servo_SetAngle(SERVO_ZAIWU, 135);
//	}else if(color_num ==angle[2]){
//		Servo_SetAngle(SERVO_ZAIWU, 255);
//	}//载物转回来
//}
