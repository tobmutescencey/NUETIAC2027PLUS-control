#ifndef NAILONG_UART_HAL_H
#define NAILONG_UART_HAL_H
#include "board_hal.h"

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

void UART_HAL_Configure(UART_HandleTypeDef* huart, USART_TypeDef* instance, uint32_t baud);
void UART_HAL_ReceiveStart(UART_HandleTypeDef* huart);
void UART_HAL_IRQHandler(UART_HandleTypeDef* huart);

/* 发送用寄存器直写，走 TXE 等待；不用 HAL_UART_Transmit（它等 TC 且带 handle 锁，
 * 中断里重入会拿不到锁直接返回 BUSY）。 */
static __inline void UART_HAL_WriteData(UART_HandleTypeDef* huart, uint8_t byte) {
    WRITE_REG(huart->Instance->DR, (uint32_t)byte);
}
static __inline void UART_HAL_WaitTxEmpty(UART_HandleTypeDef* huart) {
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TXE) == RESET) {}
}
static __inline void UART_HAL_WaitComplete(UART_HandleTypeDef* huart) {
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TC) == RESET) {}
}
#endif
