#ifndef NAILONG_BOARD_HAL_H
#define NAILONG_BOARD_HAL_H
#include "stm32f4xx_hal.h"
/* Existing project integer aliases, not a standard-peripheral API layer. */
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
void SystemClock_Config(void);
void Error_Handler(void);
#endif
