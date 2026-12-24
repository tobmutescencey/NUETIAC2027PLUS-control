#ifndef __DELAY_H
#define __DELAY_H
#include "board_hal.h"
void delay_init(u8 SYSCLK);
void delay_ms(u16 nms);
void delay_xms(u16 nms);
void delay_us(u32 nus);
void delay_ms1(uint32_t ms);
void delay_us1(uint16_t us);
void Timer6_Init(void);
uint8_t wait_ms(unsigned int ms);
extern TIM_HandleTypeDef htim6;
#endif
