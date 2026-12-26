#include "Serial.h"
#include "stm32f4xx_hal.h"
#include "uart_hal.h"

static volatile uint8_t ready;
uint8_t Serial_Ready(void) { return ready; }

/* USART1(Pi 链路) 的帧收发。初始化（时钟/引脚/波特率/NVIC）由 CubeMX 的
 * MX_USART1_UART_Init 做，这里只挂起接收。 */
void Serial_Init(void) {
#if ENABLE_VISION_PACKETS
    UART_HAL_ReceiveStart(&huart1);
#endif
    ready = 1;
}

void Serial_SendByte(uint8_t Byte) {
    UART_HAL_WriteData(&huart1, Byte);
    UART_HAL_WaitTxEmpty(&huart1);
}

#if ENABLE_VISION_PACKETS
uint8_t Serial_TxPacket[9]; /* 旧发送帧仅使用前 7 字节 */
uint8_t Serial_RxPacket[9]; /* 接收帧的 9 字节数据（不含头尾） */
volatile uint8_t Serial_RxFlag;
volatile uint32_t Serial_RxTick;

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

/* 只提交完整数据包。FIFO 已满时丢弃新到的数据包。 */
# define RX_DEPTH 4U
static uint8_t fifo[RX_DEPTH][9], payload[9], state, used;
static volatile uint8_t first, queued;
static uint32_t last_byte;
volatile uint32_t serial_dropped;

uint8_t Serial_GetRxFlag(void) {
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    const uint8_t available = queued != 0;
    if (available) {
        for (unsigned i = 0; i < sizeof payload; ++i)
            Serial_RxPacket[i] = fifo[first][i];
        first         = (first + 1U) % RX_DEPTH;
        Serial_RxFlag = --queued != 0;
    }
    __set_PRIMASK(pm);
    return available;
}

void set_Rxstate(uint8_t i) {
    state = i == 1;
    used  = 0;
}

void Serial_RxByte(uint8_t byte) {
    const uint32_t now = HAL_GetTick();
    if (now - last_byte > 20U)
        state = 0;
    last_byte = now;
    if (!state) {
        set_Rxstate(byte == 0xFF);
    } else if (used < sizeof payload) {
        payload[used++] = byte;
    } else {
        if (byte == 0xFE) {
            if (queued == RX_DEPTH) {
                ++serial_dropped;
            } else {
                const unsigned slot = (first + queued) % RX_DEPTH;
                for (unsigned i = 0; i < sizeof payload; ++i)
                    fifo[slot][i] = payload[i];
                ++queued;
                Serial_RxTick = now;
                Serial_RxFlag = 1;
            }
        }
        set_Rxstate(byte == 0xFF);
    }
}
#endif
