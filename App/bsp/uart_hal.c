#include "uart_hal.h"
#include "Serial.h"
#include "wit_c_sdk.h"

/* USART1 接收树莓派数据，交给 Serial_RxByte 处理。
 * USART2 接收维特惯性测量单元（IMU）的数据，交给 WitSerialDataIn 处理。
 */

#if ENABLE_VISION_PACKETS
static uint8_t uart1_rx_byte;
#endif
static uint8_t uart2_rx_byte;

void UART_HAL_Configure(UART_HandleTypeDef* huart, USART_TypeDef* instance, uint32_t baud) {
    if (huart->Instance != 0) {
        (void)HAL_UART_AbortReceive(huart);
    }
    huart->Instance          = instance;
    huart->Init.BaudRate     = baud;
    huart->Init.WordLength   = UART_WORDLENGTH_8B;
    huart->Init.StopBits     = UART_STOPBITS_1;
    huart->Init.Parity       = UART_PARITY_NONE;
    huart->Init.Mode         = UART_MODE_TX_RX;
    huart->Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart->Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(huart) != HAL_OK) {
        Error_Handler();
    }
}

void UART_HAL_ReceiveStart(UART_HandleTypeDef* huart) {
    uint8_t* buffer = 0;
#if ENABLE_VISION_PACKETS
    if (huart->Instance == USART1)
        buffer = &uart1_rx_byte;
#endif
    if (huart->Instance == USART2)
        buffer = &uart2_rx_byte;
    if (buffer != 0 && huart->RxState == HAL_UART_STATE_READY) {
        if (HAL_UART_Receive_IT(huart, buffer, 1) != HAL_OK) {
            Error_Handler();
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
#if ENABLE_VISION_PACKETS
    if (huart->Instance == USART1) {
        const uint8_t byte = uart1_rx_byte;
        UART_HAL_ReceiveStart(huart);
        Serial_RxByte(byte);
    }
#endif
    if (huart->Instance == USART2) {
        const uint8_t byte = uart2_rx_byte;
        /* HAL 单字节接收完成后会关 RXNE 中断，必须逐字节重挂 */
        UART_HAL_ReceiveStart(huart);
        WitSerialDataIn(byte);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
    /* 一次 ORE 不重挂就永久停收 */
#if ENABLE_VISION_PACKETS
    if (huart->Instance == USART1)
        set_Rxstate(0);
#endif
    __HAL_UART_CLEAR_OREFLAG(huart);
    UART_HAL_ReceiveStart(huart);
}
