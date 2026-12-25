#include "main.h"
#include "switch_io.h"

/* 由 MX_GPIO_Init 配置引脚。 */
uint8_t switch_pressed(void) {
    return (uint8_t)HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
}
