#include"saoma.h"
#include "usart.h"
#include<string.h>
#include"stdio.h"
#include"tongxun.h"
#include "calculate.h"

extern UART_HandleTypeDef huart6;
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern uint8_t Receive_data[16];
extern UART_HandleTypeDef huart5;
extern DMA_HandleTypeDef hdma_uart5_rx;

uint8_t received_mask = 0;
uint8_t received_finished = 0;
float motor_encoder[4];
uint8_t RxBuffer5[32];
uint8_t color_task[7];
uint16_t data_length = 0;
char str[]="hello world";
extern uint8_t tongxun_ok;

uint8_t saoma_ok = 0;

void saoma_task(void)
{


          // 过滤掉换行符和回车符
		  int j = 0;
		  for (int i = 0; i < data_length; i++)
		      {
		        if (color_task[i] != '\r' && color_task[i] != '\n')
		            {
		               color_task[j++] = color_task[i];
		            }
		       }
		  data_length = j; // 更新有效长度

		   // 在有效数据后添加字符串结束符，确保不越界
		  if(data_length < sizeof(color_task))
		      {
		        color_task[data_length] = '\0';
		      }
		  else
		      {
		        // 如果接收的数据长度等于或超过数组大小，则放在最后一个元素
		        color_task[sizeof(color_task) - 1] = '\0';
		        data_length = sizeof(color_task) - 1;
		       }

		    // 打印时显式转换为char*,映射到串口屏显示
		  printf("n0.val=%s", (char*)color_task);
          unsigned char buf[3] = {0xff, 0xff, 0xff};
		  fwrite(buf, 1, 3, stdout);   /* stdout 已重定向到串口 */
		  fflush(stdout);
		  //清除本次数据，开启新接收
		  memset(color_task,0,sizeof(color_task));
		  HAL_UART_Transmit(&huart1,(uint8_t*) str, strlen(str), 100);
		  HAL_UARTEx_ReceiveToIdle_DMA(&huart6, color_task, 7);
		  __HAL_DMA_DISABLE_IT(&hdma_usart6_rx,DMA_IT_HT);

}

void Send_to_up(uint8_t task_date[7])
{
	HAL_UART_Transmit(&huart1, color_task, 7, 1000);
}


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
   if(huart==&huart6)
   {
	   data_length = Size;  // 保存实际接收长度
	   saoma_task();
   }
   if(huart==&huart3)
     {
	  // HAL_UART_Transmit(&huart1,(uint8_t*)Receive_data, Size, 100);
 	   //tongxun_ok = 1;
//
// 	  NANO_Data_Unpack(Receive_data);
//
//   		//清除本次数据，开启新接收
//   		   memset(Receive_data, 0, sizeof(Receive_data));  // 传递数组名（即指针）
//   		  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Receive_data,sizeof(Receive_data));
//   		  __HAL_DMA_DISABLE_IT(&hdma_usart3_rx,DMA_IT_HT);
     }

	if(huart==&huart5)
	    {

		//printf(">>> All Motors Ready! <<<\r\n");
	        // 1. 检查数据长度是否符合格式
		if (Size >= 8)
		    {
		        uint8_t addr  = RxBuffer5[0];
		        uint8_t func  = RxBuffer5[1];
		        uint8_t sign  = RxBuffer5[2]; // 符号位
		       // uint8_t check = RxBuffer5[7]; // 校验位在第8字节

		        // 1. 打印原始数据，方便观察
//		        printf("RX [%d]: %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
//		                addr, RxBuffer5[0], RxBuffer5[1], RxBuffer5[2], RxBuffer5[3],
//		                RxBuffer5[4], RxBuffer5[5], RxBuffer5[6], RxBuffer5[7]);

		        // 2. 校验功能码 (0x36) 和地址
		        if (addr >= 1 && addr <= 4 && func == 0x36)
		        {
		            // 3. 解析 4 字节位置值 (大端序)
		            // 根据图片：00 01 00 00 拼接
		            uint32_t pos_raw = ((uint32_t)RxBuffer5[3] << 24) |
		                               ((uint32_t)RxBuffer5[4] << 16) |
		                               ((uint32_t)RxBuffer5[5] << 8)  |
		                               ((uint32_t)RxBuffer5[6]);

		            // 4. 处理正负号
		            float final_pos = (float)pos_raw;
		            if (sign == 0x01) {
		                final_pos = -final_pos;
		            }

		            // 5. 存入数组
		            motor_encoder[addr - 1] = final_pos;
		            received_mask |= (1 << (addr - 1));

		            // 6. 检查是否集齐 4 个电机
		            if (received_mask == 0x0F)
		            {
		                //printf(">>> All Motors Ready! <<<\r\n");
//		                printf("M1:%.0f | M2:%.0f | M3:%.0f | M4:%.0f\r\n",
//		                        motor_encoder[0], motor_encoder[1],
//		                        motor_encoder[2], motor_encoder[3]);
		                //received_finished = 1;
		                Encoder_Get_Count(); // 执行计算
		                memset(&RxBuffer5, 0, sizeof(RxBuffer5));
		                received_mask = 0;   // 清空掩码等待下一轮
		            }
		        }
		    }
		HAL_UARTEx_ReceiveToIdle_DMA(&huart5, RxBuffer5, 32);

		__HAL_DMA_DISABLE_IT(&hdma_uart5_rx,DMA_IT_HT);


		}
}

int _write(int fd, char *ptr, int len)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}
