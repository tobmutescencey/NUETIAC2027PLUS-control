#include "delay.h"

extern TIM_HandleTypeDef htim6;
static uint32_t cycles_per_us;

void delay_init(u8 SYSCLK) {
    /* DWT is a Cortex-M4 core counter. SysTick remains exclusively HAL-owned.
     * No shared counter is reset by delay_us, so nested ISR delays are safe. */
    cycles_per_us = SYSCLK;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(u32 nus) {
    /* Short chunks keep the unsigned elapsed comparison within one wrap. */
    while (nus != 0U) {
        uint32_t part  = nus > 1000000U ? 1000000U : nus;
        uint32_t start = DWT->CYCCNT;
        uint32_t ticks = part * cycles_per_us;
        while ((uint32_t)(DWT->CYCCNT - start) < ticks) {}
        nus -= part;
    }
}

void delay_xms(u16 nms) { delay_us((u32)nms * 1000U); }
void delay_ms(u16 nms) {
    /* Retain the original 200ms subdivision and 16-bit argument. */
    u8 repeat  = nms / 200U;
    u16 remain = nms % 200U;
    while (repeat != 0U) {
        delay_xms(200U);
        --repeat;
    }
    if (remain != 0U) {
        delay_xms(remain);
    }
}

void Timer6_Init(void) {
    /* Original init only enabled this clock; do not start or configure it yet. */
    __HAL_RCC_TIM6_CLK_ENABLE();
    htim6.Instance = TIM6;
}

static void tim6_start(uint32_t prescaler, uint32_t period) {
    /* Do not HAL_TIM_Base_Init/Stop here: resetting CNT would change the
     * original shared-one-shot behavior if a nested caller reuses TIM6. */
    __HAL_TIM_SET_PRESCALER(&htim6, prescaler);
    __HAL_TIM_SET_AUTORELOAD(&htim6, period);
    /* HAL_TIM_GenerateEvent takes a handle lock and can drop UG on re-entry.
     * Keep the original unlocked one-shot event write in this one place. */
    WRITE_REG(htim6.Instance->EGR, TIM_EVENTSOURCE_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    SET_BIT(htim6.Instance->CR1, TIM_CR1_OPM);
    __HAL_TIM_ENABLE(&htim6);
}

void delay_us1(uint16_t us) {
    tim6_start(84U - 1U, us);
    while (__HAL_TIM_GET_FLAG(&htim6, TIM_FLAG_UPDATE) == RESET) {}
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
}

void delay_ms1(uint32_t ms) {
    /* Intentionally retain ARR=ms*2 (including count+1 and 16-bit overflow). */
    tim6_start(42000U - 1U, ms * 2U);
    while (__HAL_TIM_GET_FLAG(&htim6, TIM_FLAG_UPDATE) == RESET) {}
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
}

uint8_t wait_ms(unsigned int ms) {
    tim6_start(42000U - 1U, ms * 2U);
    /* Original returned an indeterminate value; no original caller exists. */
    return 0U;
}
