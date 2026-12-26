#include "imu.h"
#include "stm32f4xx_hal.h"
#include "uart_hal.h"
#include "wit_c_sdk.h"

float realbaud                           = 0;
static volatile uint32_t imu_angle_count = 0;
static volatile uint32_t imu_angle_tick  = 0;
static const uint32_t c_uiBaud[10]       = {0,     4800,   9600,   19200,  38400,
                                            57600, 115200, 230400, 460800, 921600};
static uint8_t AutoScanSensor(void);
static void Uart2Send(uint8_t* p_data, uint32_t uiSize);
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum);
static void Delayms(uint16_t ucMs);

uint8_t imu_init(void) {
    WitInit(WIT_PROTOCOL_NORMAL, 0x50);
    WitSerialWriteRegister(Uart2Send);
    WitRegisterCallBack(SensorDataUpdata);
    WitDelayMsRegister(Delayms);
    if (!AutoScanSensor())
        return 0;
    /* 解锁写寄存器 + 输出率 100Hz */
    if (WitWriteReg(KEY, KEY_UNLOCK) != WIT_HAL_OK)
        return 0;
    HAL_Delay(10);
    if (WitWriteReg(RRATE, RRATE_100HZ) != WIT_HAL_OK)
        return 0;
    HAL_Delay(50);
    return 1;
}

static void Usart2Init(unsigned int uiBaud) {
    /* 配置引脚和中断优先级。 */
    UART_HAL_Configure(&huart2, USART2, uiBaud);
    UART_HAL_ReceiveStart(&huart2);
}

static void Uart2Send(uint8_t* p_data, uint32_t uiSize) {
    unsigned int i;
    for (i = 0; i < uiSize; i++) {
        UART_HAL_WaitTxEmpty(&huart2);
        UART_HAL_WriteData(&huart2, *p_data++);
    }
    UART_HAL_WaitComplete(&huart2);
}

static void Delayms(uint16_t ucMs) { HAL_Delay(ucMs); }

/* 仅在 SDK 完整更新航向寄存器后发布新样本。 */
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum) {
    if (uiReg <= Yaw && Yaw - uiReg < uiRegNum) {
        imu_angle_tick = HAL_GetTick();
        ++imu_angle_count;
    }
}

static uint8_t AutoScanSensor(void) {
    int i, iRetry;

    for (i = 1; i < 10; i++) {
        Usart2Init(c_uiBaud[i]);
        realbaud = c_uiBaud[i];
        iRetry   = 2;
        do {
            const uint32_t before = imu_angle_count;
            WitReadReg(Roll, 3);
            HAL_Delay(100);
            if (imu_angle_count != before) {
                return 1;
            }
            iRetry--;
        } while (iRetry);
    }
    return 0;
}

uint8_t imu_zero_yaw(void) {
    if (WHT101_ANGLEZCali() != WIT_HAL_OK)
        return 0;
    const uint32_t start  = HAL_GetTick();
    const uint32_t before = imu_angle_count;
    while (imu_angle_count - before < 2U) {
        if (HAL_GetTick() - start >= 300U)
            return 0;
        HAL_Delay(1);
    }
    HAL_Delay(20);
    return 1;
}

uint8_t imu_read_yaw(float* yaw_deg, uint32_t max_age_ms) {
    /* USART2 优先级高于 PID，航向和时间戳必须来自同一帧。 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const int16_t raw    = sReg[Yaw];
    const uint32_t count = imu_angle_count;
    const uint32_t age   = HAL_GetTick() - imu_angle_tick;
    __set_PRIMASK(primask);
    if (!count || age > max_age_ms)
        return 0;
    *yaw_deg = raw * (180.0f / 32768.0f);
    return 1;
}
