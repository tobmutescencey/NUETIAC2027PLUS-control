#include "delay.h"
#include "stm32f4xx_hal.h"

/* DWT 只用于控制中断耗时统计。毫秒延时统一使用 HAL_Delay。 */
void cycle_counter_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
