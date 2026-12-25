#include "can_zdt.h"

/* 基于 ZHANGDATOU 的 Emm V5 bxCAN 示例，将传输层适配到 HAL。 */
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
    /* 沿用原中断处理方式，每次中断只读取一帧。 */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) != HAL_OK) {
        return;
    }

    can.CAN_RxMsg.IDE = (uint8_t)header.IDE;
    /* 与原标准外设库（SPL）实现一致，本帧未使用的标识符字段保留原值。 */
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
    if (header.IDE != CAN_ID_EXT || header.RTR != CAN_RTR_DATA || header.DLC > 8)
        return;
    can_OnRxFrame(can.CAN_RxMsg.ExtId, can.CAN_RxMsg.Data, can.CAN_RxMsg.DLC);
}

/* TIM4 每批生成 4 帧 CPOS 查询和 4 帧速度指令，SysTick 每毫秒发送一帧。
 * 同一时刻只允许一个邮箱待发送，避免 CAN 标识符仲裁打乱帧顺序。
 * 保持发送中断关闭，由本服务统一处理 RQCP 和 TXOK 标志。 */
#define TX_CAP 12U
static MotorCanTxFrame queue[TX_CAP];
static uint8_t head, count, watching, stop_index;
static uint32_t pending, sent_ms, control_ms, queued_ms;
static volatile MotorCanFault fault;

MotorCanFault can_fault(void) { return fault; }

/* 调用前须屏蔽中断。若正在取消发送，
 * 须等邮箱释放后再提交下一帧。 */
void can_cancel_pending(void) {
    head = count = 0;
    if (pending) {
        if (HAL_CAN_IsTxMessagePending(&hcan1, pending))
            HAL_CAN_AbortTxRequest(&hcan1, pending);
        pending = 0;
    }
}

static void trip(MotorCanFault reason) {
    if (!fault)
        fault = reason;
    can_cancel_pending();
}

void can_control_tick(void) {
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    control_ms = HAL_GetTick();
    watching = 1;
    /* 主循环可能刚在 TIM4 中断前中止运动，将四帧停车指令放入队列。 */
    if (!fault && count && control_ms - queued_ms >= 12U)
        trip(CAN_FAULT_DEADLINE);
    __set_PRIMASK(pm);
}

void can_SendCmd(__IO uint8_t* cmd, uint8_t len) {
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (!fault) {
        if (len < 3 || (len - 2U + 6U) / 7U > TX_CAP - count) {
            trip(CAN_FAULT_QUEUE);
        } else {
            if (!count)
                queued_ms = HAL_GetTick();
            uint8_t part = 0;
            for (unsigned i = 2; i < len;) {
                MotorCanTxFrame f = {.ExtId = ((uint32_t)cmd[0] << 8) | part++,
                                     .IDE = CAN_ID_EXT, .RTR = CAN_RTR_DATA, .DLC = 1};
                f.Data[0] = cmd[1];
                while (i < len && f.DLC < 8)
                    f.Data[f.DLC++] = cmd[i++];
                queue[(head + count++) % TX_CAP] = f;
            }
        }
    }
    __set_PRIMASK(pm);
}

static void pump(uint32_t now) {
    if (watching && !fault && now - control_ms > 40U)
        trip(CAN_FAULT_CONTROL);
    if (pending) {
        if (HAL_CAN_IsTxMessagePending(&hcan1, pending)) {
            if (now - sent_ms >= 4U)
                trip(CAN_FAULT_DEADLINE);
            return;
        }
        const uint32_t ok = pending == CAN_TX_MAILBOX0 ? CAN_TSR_TXOK0
                          : pending == CAN_TX_MAILBOX1 ? CAN_TSR_TXOK1 : CAN_TSR_TXOK2;
        pending = 0;
        if (!(hcan1.Instance->TSR & ok))
            trip(CAN_FAULT_TX);
    }
    if (!count && !fault)
        return;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3U) {
        if (!fault)
            trip(CAN_FAULT_SUBMIT);
        return;
    }
    MotorCanTxFrame f;
    if (fault) {
        /* 故障锁存至复位。即使控制周期丢失，也要持续向四个地址轮流发送
         * F6 停车指令（0 RPM，立即执行，无需同步）。 */
        f = (MotorCanTxFrame){.ExtId = (uint32_t)(1U + stop_index) << 8,
             .IDE = CAN_ID_EXT, .RTR = CAN_RTR_DATA, .DLC = 7,
             .Data = {0xF6, 0, 0, 0, 0, 0, 0x6B}};
        stop_index = (stop_index + 1U) % 4U;
    } else {
        f = queue[head];
        head = (head + 1U) % TX_CAP;
        --count;
    }
    CAN_TxHeaderTypeDef hdr = {.ExtId = f.ExtId, .IDE = f.IDE, .RTR = f.RTR, .DLC = f.DLC};
    /* 所有邮箱均已空闲。复用邮箱前先清除上次发送的完成标志
     * （向对应位写 1 清除）。 */
    hcan1.Instance->TSR = CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2;
    uint32_t box;
    if (HAL_CAN_AddTxMessage(&hcan1, &hdr, f.Data, &box) != HAL_OK) {
        trip(CAN_FAULT_SUBMIT);
        return;
    }
    can.CAN_TxMsg = f;
    pending = box;
    sent_ms = now;
}

void can_service_ms(void) {
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    pump(HAL_GetTick());
    __set_PRIMASK(pm);
}
