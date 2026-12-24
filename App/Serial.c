#include "Serial.h"
#include "board_hal.h"
#include "uart_hal.h"

uint8_t Serial_TxPacket[9];      /* 发送帧：FF + 9 字节 + FE */
uint8_t Serial_RxPacket[9];      /* 接收帧的 9 字节数据（不含头尾） */
uint8_t Serial_RxFlag;
volatile uint32_t Serial_RxTick;

/* USART1(Pi 链路) 的帧收发。初始化（时钟/引脚/波特率/NVIC）由 CubeMX 的
 * MX_USART1_UART_Init 做，这里只挂起接收。 */
void Serial_Init(void) { UART_HAL_ReceiveStart(&huart1); }

void Serial_SendByte(uint8_t Byte) {
    UART_HAL_WriteData(&huart1, Byte);
    UART_HAL_WaitTxEmpty(&huart1);
}

void Serial_SendArray(uint8_t* Array, uint16_t Length) {
    for (uint16_t i = 0; i < Length; i++) {
        Serial_SendByte(Array[i]);
    }
}

void Serial_SendPacket(void) {
    Serial_SendByte(0xFF);
    Serial_SendArray(Serial_TxPacket, 7);
    Serial_SendByte(0xFE);
}

uint8_t Serial_GetRxFlag(void) {
    if (Serial_RxFlag == 1) {
        Serial_RxFlag = 0;
        return 1;
    }
    return 0;
}

static uint8_t RxState = 0;

void set_Rxstate(uint8_t i) { RxState = i; }

/* 状态机：0 等 0xFF 包头 / 1 收 9 字节 / 2 等 0xFE 包尾 */
void Serial_RxByte(uint8_t RxData) {
    static uint8_t pRxPacket = 0;
    if (RxState == 0) {
        if (RxData == 0xFF) {
            RxState   = 1;
            pRxPacket = 0;
        }
    } else if (RxState == 1) {
        Serial_RxPacket[pRxPacket] = RxData;
        pRxPacket++;
        if (pRxPacket >= 9) {
            RxState = 2;
        }
    } else if (RxState == 2) {
        if (RxData == 0xFE) {
            RxState       = 0;
            Serial_RxFlag = 1;
            Serial_RxTick = HAL_GetTick();
        }
    }
}
