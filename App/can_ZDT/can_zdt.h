#ifndef __CAN_H
#define __CAN_H

#include "board.h"
#include <stdbool.h>

/* Application protocol snapshots, independent of ST driver message types. */
typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint8_t IDE;
    uint8_t RTR;
    uint8_t DLC;
    uint8_t Data[8];
} MotorCanTxFrame;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint8_t IDE;
    uint8_t RTR;
    uint8_t DLC;
    uint8_t Data[8];
    uint8_t FMI;
} MotorCanRxFrame;

typedef struct {
    __IO MotorCanRxFrame CAN_RxMsg;
    __IO MotorCanTxFrame CAN_TxMsg;
    __IO bool rxFrameFlag;
} CAN_t;

void can_SendCmd(__IO uint8_t* cmd, uint8_t len);
extern __IO CAN_t can;

#endif
