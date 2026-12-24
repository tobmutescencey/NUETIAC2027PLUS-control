#include "imu.h"
#include "board_hal.h"
#include "delay.h"
#include "uart_hal.h"                 // Device header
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
static void AutoScanSensor(void);
static void SensorUartSend(uint8_t* p_data, uint32_t uiSize);
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum);
static void Delayms(uint16_t ucMs);
void Usart2Init(unsigned int uiBaud); // 函数的提前声明

void imu_init(void) {
    WitInit(WIT_PROTOCOL_NORMAL, 0x50);
    WitSerialWriteRegister(SensorUartSend);
    WitRegisterCallBack(SensorDataUpdata);
    WitDelayMsRegister(Delayms);
    Usart2Init(115200);
    AutoScanSensor();
    /* 原 app.c 在 imu_init 之后做的两件事，收进这里：解锁写寄存器 + 输出率 100Hz */
    WitWriteReg(KEY, KEY_UNLOCK);
    delay_ms1(10);
    WitWriteReg(RRATE, RRATE_100HZ);
    delay_ms1(50);
}

void Usart2Init(unsigned int uiBaud) {
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    gpio.Pin       = GPIO_PIN_5;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &gpio);
    gpio.Pin  = GPIO_PIN_6;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOD, &gpio);
    UART_HAL_Configure(&huart2, USART2, uiBaud);
    UART_HAL_ReceiveStart(&huart2);
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_2);
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void Uart2Send(unsigned char* p_data, unsigned int uiSize) {
    unsigned int i;
    for (i = 0; i < uiSize; i++) {
        UART_HAL_WaitTxEmpty(&huart2);
        UART_HAL_WriteData(&huart2, *p_data++);
    }
    UART_HAL_WaitComplete(&huart2);
}

static void ShowHelp(void) {
    //	printf("\r\n************************	 WIT_SDK_DEMO	************************");
    //	printf("\r\n************************          HELP           ************************\r\n");
    //	printf("UART SEND:a\\r\\n   Acceleration calibration.\r\n");
    //	printf("UART SEND:m\\r\\n   Magnetic field calibration,After calibration send:   e\\r\\n to
    // indicate the end\r\n"); 	printf("UART SEND:U\\r\\n   Bandwidth increase.\r\n"); 	printf("UART
    // SEND:u\\r\\n   Bandwidth reduction.\r\n"); 	printf("UART SEND:B\\r\\n   Baud rate
    // increased to 115200.\r\n"); 	printf("UART SEND:b\\r\\n   Baud rate reduction to
    // 9600.\r\n"); 	printf("UART SEND:R\\r\\n   The return rate increases to 10Hz.\r\n");
    // printf("UART SEND:r\\r\\n   The return rate reduction to 1Hz.\r\n"); 	printf("UART
    // SEND:C\\r\\n   Basic return content: acceleration, angular velocity, angle, magnetic
    // field.\r\n"); 	printf("UART SEND:c\\r\\n Return content: acceleration.\r\n"); 	printf("UART
    // SEND:h\\r\\n   help.\r\n");
    //	printf("******************************************************************************\r\n");
}

static void SensorUartSend(uint8_t* p_data, uint32_t uiSize) { Uart2Send(p_data, uiSize); }

static void Delayms(uint16_t ucMs) { delay_ms(ucMs); }

static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum) {
    int i;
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

static void AutoScanSensor(void) {
    int i, iRetry;

    for (i = 1; i < 10; i++) {
        Usart2Init(c_uiBaud[i]);
        realbaud = c_uiBaud[i];
        iRetry   = 2;
        do {
            s_cDataUpdate = 0;
            WitReadReg(AX, 3);
            delay_ms(100);
            if (s_cDataUpdate != 0) {
                ShowHelp();
                return;
            }
            iRetry--;
        } while (iRetry);
    }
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
