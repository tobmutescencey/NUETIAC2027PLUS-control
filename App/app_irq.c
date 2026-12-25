/* Cube 侧 stm32f4xx_it.c 只负责清标志 → HAL 回调，业务在这里。
 * 中断归属（现在只有轮，TIM2 舵机中断没启用）：
 *   TIM4 20ms  → odom_tick() 轮询编码器 → motion_tick() 控制节拍（app_irq_init 启动）
 *   EXTI0 PA0  → 按键，向树莓派发 0x72 让它重启视觉（旧 exti.c 的行为）
 */
#include "app_irq.h"
#include "board_hal.h"
#include "motion.h"
#include "can_zdt.h"
#include "odom.h"
#include "Serial.h"

extern TIM_HandleTypeDef htim4;

volatile uint32_t control_max_cycles, control_overruns;

uint8_t app_irq_init(void) {
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    HAL_NVIC_ClearPendingIRQ(TIM4_IRQn);
    return HAL_TIM_Base_Start_IT(&htim4) == HAL_OK;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
    if (htim->Instance == TIM4) {
        const uint32_t start = DWT->CYCCNT;
        can_control_tick();
        odom_tick();
        motion_tick();
        const uint32_t elapsed = DWT->CYCCNT - start;
        if (elapsed > control_max_cycles)
            control_max_cycles = elapsed;
        if (elapsed >= SystemCoreClock / 50U)
            ++control_overruns;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_0 && Serial_Ready()) {
        Serial_SendByte(0x72);
    }
}
