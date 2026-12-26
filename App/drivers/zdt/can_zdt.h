#ifndef __CAN_H
#define __CAN_H

#include "board.h"
#include <stdbool.h>

/* 应用层协议快照，独立于 ST 驱动的报文类型。 */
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

void can_OnRxFrame(uint32_t ext_id, const volatile uint8_t* data, uint8_t dlc);
void can_SendCmd(__IO uint8_t* cmd, uint8_t len);
extern __IO CAN_t can;

typedef enum {
    CAN_FAULT_NONE,
    CAN_FAULT_QUEUE,
    CAN_FAULT_SUBMIT,
    CAN_FAULT_TX,
    CAN_FAULT_DEADLINE,
    CAN_FAULT_CONTROL
} MotorCanFault;
MotorCanFault can_fault(void);
void can_control_tick(void);
void can_service_ms(void);
void can_cancel_pending(void);

#endif
