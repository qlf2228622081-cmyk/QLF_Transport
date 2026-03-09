
#ifndef USER_DELAY_H_
#define USER_DELAY_H_

#include "main.h"
#include "stm32f4xx_hal.h"

void Delay_Init(uint8_t SysCLK);
void Delay_us(uint32_t nus);
void Delay_ms(uint32_t nms);



#endif /* USER_DELAY_H_ */
