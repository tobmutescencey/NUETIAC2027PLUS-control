#ifndef __BOARD_H
#define __BOARD_H

#include "stm32f4xx_hal.h"

extern CAN_HandleTypeDef hcan1;

uint8_t can_bus_init(void);

#endif
