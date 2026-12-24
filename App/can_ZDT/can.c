#include "can_zdt.h"

/* Emm V5 bxCAN example by ZHANGDATOU: HAL transport adaptation. */
__IO CAN_t can = {0};

/* 应用层回帧钩子（默认空实现；odom.c 里覆盖成强符号来解析 S_CPOS 回帧） */
__attribute__((weak)) void can_OnRxFrame(uint32_t ext_id, const volatile uint8_t* data, uint8_t dlc) {
    (void)ext_id;
    (void)data;
    (void)dlc;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    uint8_t index;

    if (hcan != &hcan1) {
        return;
    }
    /* Consume exactly one frame per IRQ, matching the original handler. */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK) {
        return;
    }

    can.CAN_RxMsg.IDE = (uint8_t)header.IDE;
    /* The inactive identifier retains its previous value in the SPL code. */
    if (header.IDE == CAN_ID_STD) {
        can.CAN_RxMsg.StdId = header.StdId;
    } else {
        can.CAN_RxMsg.ExtId = header.ExtId;
    }
    can.CAN_RxMsg.RTR = (uint8_t)header.RTR;
    can.CAN_RxMsg.DLC = (uint8_t)header.DLC;
    can.CAN_RxMsg.FMI = (uint8_t)header.FilterMatchIndex;
    for (index = 0; index < 8; ++index) {
        can.CAN_RxMsg.Data[index] = data[index];
    }
    can.rxFrameFlag = true;
    can_OnRxFrame(can.CAN_RxMsg.ExtId, can.CAN_RxMsg.Data, can.CAN_RxMsg.DLC);
}

void can_SendCmd(__IO uint8_t* cmd, uint8_t len) {
    __IO uint8_t i = 0, j = 0, k = 0, l = 0, packNum = 0;
    CAN_TxHeaderTypeDef header;
    uint8_t data[8];
    uint32_t mailbox;
    uint8_t index;

    j = len - 2;
    while (i < j) {
        k                     = j - i;
        can.CAN_TxMsg.StdId   = 0x00;
        can.CAN_TxMsg.ExtId   = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;
        can.CAN_TxMsg.Data[0] = cmd[1];
        can.CAN_TxMsg.IDE     = CAN_ID_EXT;
        can.CAN_TxMsg.RTR     = CAN_RTR_DATA;

        if (k < 8) {
            for (l = 0; l < k; l++, i++) {
                can.CAN_TxMsg.Data[l + 1] = cmd[i + 2];
            }
            can.CAN_TxMsg.DLC = k + 1;
        } else {
            for (l = 0; l < 7; l++, i++) {
                can.CAN_TxMsg.Data[l + 1] = cmd[i + 2];
            }
            can.CAN_TxMsg.DLC = 8;
        }

        header.StdId              = can.CAN_TxMsg.StdId;
        header.ExtId              = can.CAN_TxMsg.ExtId;
        header.IDE                = can.CAN_TxMsg.IDE;
        header.RTR                = can.CAN_TxMsg.RTR;
        header.DLC                = can.CAN_TxMsg.DLC;
        header.TransmitGlobalTime = DISABLE;
        for (index = 0; index < 8; ++index) {
            data[index] = can.CAN_TxMsg.Data[index];
        }
        /* 只有 3 个发送邮箱；50ms 一拍里 odom 4 条读请求 + 4 帧轮速会撞邮箱。
         * 等空位（有界，总线挂了不至于死在中断里），不再靠调用方在外面 delay。 */
        for (uint32_t guard = 0;
             HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0u && guard < 20000u; ++guard) {
        }
        (void)HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox);
        ++packNum;
    }
}

