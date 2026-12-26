#include "main.h"
#include "LED.h"

/* 引脚由 MX_GPIO_Init 配置，应用层沿用从 0 开始的编号。 */
void LED_Init(void) { LED_Toggle(); }
void LED_Toggle0(void) { HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin); }
void LED_Toggle1(void) { HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin); }
void LED_Toggle2(void) { HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin); }
void LED_Toggle(void) { LED_Toggle0(); LED_Toggle1(); }
