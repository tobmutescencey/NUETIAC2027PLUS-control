#ifndef __SERIAL_H
#define __SERIAL_H
#include <stdint.h>

/* USART1：树莓派链路，115200，FF + 载荷 + FE；保留原发送 7 字节、接收 9 字节 */
extern uint8_t Serial_TxPacket[9];
extern uint8_t Serial_RxPacket[9];
extern volatile uint8_t Serial_RxFlag;
uint8_t Serial_Ready(void);
extern volatile uint32_t Serial_RxTick;

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t* Array, uint16_t Length);
void Serial_SendPacket(void);
void Serial_RxByte(uint8_t RxData); /* uart_hal.c 的 USART1 回调喂进来 */
void set_Rxstate(uint8_t i);
uint8_t Serial_GetRxFlag(void);

#endif
