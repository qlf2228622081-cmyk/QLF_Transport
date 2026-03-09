/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include"mpu.h"
#include <string.h>
#include <stdio.h>
#include"tongxun.h"
#include "calculate.h"
#include"m.h"
#include"delay.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern uint8_t color_task[];
extern uint8_t RxBuffer5[32];
uint8_t Receive_data[16];
extern uint8_t tongxun_ok;
extern UART_HandleTypeDef huart5;
extern DMA_HandleTypeDef hdma_uart5_rx;
extern uint8_t in_pos;
extern uint8_t received_mask;
uint32_t last_ctrl_time = 0;
extern uint8_t encoder_sign;
extern uint8_t motor_index;
extern double x_local;     // 世界坐标系 X (单位: mm)
extern double y_local;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_UART5_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */
 // HAL_TIM_Base_Start_IT(&htim2);
  Delay_Init(72);
  //HWT101_Init();
  //IMU_Init();
  HAL_UARTEx_ReceiveToIdle_DMA(&huart6, color_task, 7);
  __HAL_DMA_DISABLE_IT(&hdma_usart6_rx,DMA_IT_HT);

  HAL_UARTEx_ReceiveToIdle_DMA(&huart5, RxBuffer5, 32);
  __HAL_DMA_DISABLE_IT(&hdma_uart5_rx,DMA_IT_HT);

  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Receive_data, sizeof(Receive_data));
   __HAL_DMA_DISABLE_IT(&hdma_usart3_rx,DMA_IT_HT);
//
  // PID_Config_Init();
     motor_en(in_id,a);
     Servo_Init();
     grab_turntable_B(1);
//   Emm_V5_En_Control(5, 1, 0);
     //Delay_ms(2000);
//   Emm_V5_Pos_Control(5, 1, 300, 0, 32000, 1, 0);
//   ControlYuntai(2500, 1, 400, 50);
    // Chassis_Visual_Pos(2, 640, 360, 0,0);
     //Tower_target_updata(1620, 0,0,200,20);




//   Chassis_Go_Pos(220, 220, 0,0);//出库
//   Chassis_Go_Pos(440,0, 0, 0);//二维码
//   Chassis_Go_Pos(830,-50, 0, 0);//无聊盘
//   Chassis_Go_Pos(-400,0, 90, 0);//T1路口
//   Chassis_Go_Pos(2020,0, 90, 0);//粗加工区
//   Chassis_Go_Pos(0,0, 180, 0);//粗加工区
//   Chassis_Go_Pos(-800,0, 90, 0);
//   Chassis_Go_Pos(-850,0, 90, 0);//精加工区
//   Chassis_Go_Pos(-880,0, 90, 0);//
//   Chassis_Go_Pos(-480,0, 0, 0);//

//   Chassis_Go_Pos(440,0, 0, 0);
//
//   Chassis_Go_Pos(440,0, 0, 0);
//   Chassis_Go_Pos(440,0, 0, 0);
//   Chassis_Go_Pos(440,0, 0, 0);
//   motor_allclear(in_id);
//   Delay_ms(1000);
   //Move_Fixed_Distance(220, 0, 0, 1000);
//   Delay_ms(2000);
//   motor_allclear(in_id);
//   Delay_ms(2000);
//   Move_Fixed_Distance(-220, 0, 0, 1000);
//   Move_Fixed_Distance(440, 0, 0, 1000);//二维码
//   Move_Fixed_Distance(830, -50, 0, 1000);//物料盘
//   Move_Fixed_Distance(-400, 0, 0, 1000);
//   Move_Fixed_Distance(0, 0, 90, 100);
//   Move_Fixed_Distance(2020, 0, 0, 1000);
//   Move_Fixed_Distance(0, 0, 90, 1000);
//   Move_Fixed_Distance(-800, 0, 0, 1000);
//   Move_Fixed_Distance(0, 0, -90, 1000);
//   Move_Fixed_Distance(-850, 0, 0, 1000);
//   Move_Fixed_Distance(-880, 0, 0, 1000);
//   Move_Fixed_Distance(0, 0, -90, 1000);
//   Move_Fixed_Distance(-480, 0, 0, 1000);
//   Move_Fixed_Distance(-400, 0, 0, 1000);
//   Move_Fixed_Distance(0, 0, 90, 100);
//   Move_Fixed_Distance(2020, 0, 0, 1000);
//   Move_Fixed_Distance(0, 0, 90, 1000);
//   Move_Fixed_Distance(-800, 0, 0, 1000);
//   Move_Fixed_Distance(0, 0, -90, 1000);
//   Move_Fixed_Distance(-850, 0, 0, 1000);
//   Move_Fixed_Distance(-880, 0, 0, 1000);
//   Move_Fixed_Distance(0, 0, -90, 1000);
//   Move_Fixed_Distance(-480, 0, 0, 1000);
//
//   Move_Fixed_Distance(-440, 0, 0, 1000);//二维码

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	 // Encoder_sent();
//	    char buf[64];
//	    int len = sprintf(buf, "x_local:%.2f y_local:%.2f ", (float)x_local, (float)y_local);
//	    HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 10);
	  //Encoder_Get_Count();
//	  if(in_pos == 0){
//	  Control_Loop(200, 0,0);}
	 // printf(">>> All Motors Ready! <<<\r\n");
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	 //
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 72;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
