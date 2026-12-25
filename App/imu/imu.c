#include "imu.h"
#include "board_hal.h"
#include "delay.h"
#include "uart_hal.h"                 // 串口设备头文件
#include "wit_c_sdk.h"

#define ACC_UPDATE   0x01
#define GYRO_UPDATE  0x02
#define ANGLE_UPDATE 0x04
#define MAG_UPDATE   0x08
#define READ_UPDATE  0x80

float realbaud                     = 0;
volatile uint32_t imu_angle_count  = 0;
volatile uint32_t imu_angle_tick   = 0;
static volatile char s_cDataUpdate = 0;
const uint32_t c_uiBaud[10] = {0, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};
static uint8_t AutoScanSensor(void);
static void SensorUartSend(uint8_t* p_data, uint32_t uiSize);
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum);
static void Delayms(uint16_t ucMs);
void Usart2Init(unsigned int uiBaud); // 函数的提前声明

uint8_t imu_init(void) {
    WitInit(WIT_PROTOCOL_NORMAL, 0x50);
    WitSerialWriteRegister(SensorUartSend);
    WitRegisterCallBack(SensorDataUpdata);
    WitDelayMsRegister(Delayms);
    if (!AutoScanSensor())
        return 0;
    /* 原 app.c 在 imu_init 之后做的两件事，收进这里：解锁写寄存器 + 输出率 100Hz */
    if (WitWriteReg(KEY, KEY_UNLOCK) != WIT_HAL_OK)
        return 0;
    delay_ms1(10);
    if (WitWriteReg(RRATE, RRATE_100HZ) != WIT_HAL_OK)
        return 0;
    delay_ms1(50);
    return 1;
}

void Usart2Init(unsigned int uiBaud) {
    /* 由 MX_USART2_UART_Init 配置引脚和中断优先级。 */
    UART_HAL_Configure(&huart2, USART2, uiBaud);
    UART_HAL_ReceiveStart(&huart2);
}

void Uart2Send(unsigned char* p_data, unsigned int uiSize) {
    unsigned int i;
    for (i = 0; i < uiSize; i++) {
        UART_HAL_WaitTxEmpty(&huart2);
        UART_HAL_WriteData(&huart2, *p_data++);
    }
    UART_HAL_WaitComplete(&huart2);
}

static void SensorUartSend(uint8_t* p_data, uint32_t uiSize) { Uart2Send(p_data, uiSize); }

static void Delayms(uint16_t ucMs) { delay_ms(ucMs); }

static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum) {
    uint32_t i;
    for (i = 0; i < uiRegNum; i++) {
        switch (uiReg) {
            //            case AX:
            //            case AY:
        case AZ:
            s_cDataUpdate |= ACC_UPDATE;
            break;
            //            case GX:
            //            case GY:
        case GZ:
            s_cDataUpdate |= GYRO_UPDATE;
            break;
            //            case HX:
            //            case HY:
        case HZ:
            s_cDataUpdate |= MAG_UPDATE;
            break;
            //            case Roll:
            //            case Pitch:
        case Yaw:
            s_cDataUpdate |= ANGLE_UPDATE;
            imu_angle_tick = HAL_GetTick();
            imu_angle_count++;
            break;
        default: s_cDataUpdate |= READ_UPDATE; break;
        }
        uiReg++;
    }
}

static uint8_t AutoScanSensor(void) {
    int i, iRetry;

    for (i = 1; i < 10; i++) {
        Usart2Init(c_uiBaud[i]);
        realbaud = c_uiBaud[i];
        iRetry   = 2;
        do {
            s_cDataUpdate = 0;
            WitReadReg(Roll, 3);
            delay_ms(100);
            if (s_cDataUpdate & ANGLE_UPDATE) {
                return 1;
            }
            iRetry--;
        } while (iRetry);
    }
    return 0;
}

void imu_scan(float* fAcc, float* fGyro, float* fAngle) {
    int16_t acc[3], gyro[3], angle[3];
    uint32_t primask = __get_PRIMASK();
    /* USART2 优先级高于 PID：快照期间避免一半旧帧、一半新帧。 */
    __disable_irq();
    for (int i = 0; i < 3; i++) {
        acc[i]   = sReg[AX + i];
        gyro[i]  = sReg[GX + i];
        angle[i] = sReg[Roll + i];
    }
    __set_PRIMASK(primask);
    for (int i = 0; i < 3; i++) {
        fAcc[i]   = acc[i] / 32768.0f * 16.0f;
        fGyro[i]  = gyro[i] / 32768.0f * 2000.0f;
        fAngle[i] = angle[i] / 32768.0f * 180.0f;
    }
}

uint8_t imu_yaw_is_fresh(uint32_t max_age_ms) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t count     = imu_angle_count;
    uint32_t last_tick = imu_angle_tick;
    uint32_t now       = HAL_GetTick();
    __set_PRIMASK(primask);
    return count != 0 && (uint32_t)(now - last_tick) <= max_age_ms;
}
