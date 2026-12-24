#ifndef __BOARD_H
#define __BOARD_H

#include "board_hal.h"

extern CAN_HandleTypeDef hcan1;

void can_bus_init(void);

#endif
