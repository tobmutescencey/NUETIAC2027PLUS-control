#include "board.h"
#include "chassis_config.h"

/* CAN1 的时钟、引脚、速率(500k)、NVIC 由 CubeMX 的 MX_CAN1_Init 做（Core/Src/can.c） */

uint8_t can_bus_init(void) {
    /* 地址冲突会让底盘速度帧或故障停车帧误发到机械臂。 */
    for (unsigned i = 0; i < 4; ++i) {
        if (WHEEL_ADDR[i] == ARM_LIFT_ADDR || WHEEL_ADDR[i] == ARM_PUSH_ADDR)
            return 0;
    }

    GPIO_InitTypeDef gpio    = {0};
    CAN_FilterTypeDef filter = {0};

    /* PA12 = CAN1_TX (NOPULL)，PA11 = CAN1_RX 上拉，沿用旧 board.c */
    gpio.Pin       = GPIO_PIN_11;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 保留原过滤配置：只放行扩展帧（Emm_V5 用 29 位扩展 ID） */
    filter.FilterBank           = 1;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0;
    filter.FilterIdLow          = CAN_ID_EXT;
    filter.FilterMaskIdHigh     = 0;
    filter.FilterMaskIdLow      = CAN_ID_EXT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation     = ENABLE;
    /* F407 双 bxCAN：bank 0..13 归 CAN1 */
    filter.SlaveStartFilterBank = 14;
    return HAL_CAN_ConfigFilter(&hcan1, &filter) == HAL_OK && HAL_CAN_Start(&hcan1) == HAL_OK
        && HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) == HAL_OK;
}
