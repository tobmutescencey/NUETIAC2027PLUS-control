#include "delay.h"

extern TIM_HandleTypeDef htim6;
static uint32_t cycles_per_us;

void delay_init(u8 SYSCLK) {
    /* 延时使用 Cortex-M4 内核的 DWT 周期计数器，SysTick 仍由 HAL 独占。
     * delay_us 不会重置共享计数器，嵌套中断中的延时互不干扰。 */
    cycles_per_us = SYSCLK;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(u32 nus) {
    /* 分段延时，使每段的无符号计数差都在一个回绕周期内。 */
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
    /* 沿用原来的 16 位参数，每 200 ms 分一段。 */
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
    /* 沿用原初始化流程，仅使能时钟，暂不配置或启动定时器。 */
    __HAL_RCC_TIM6_CLK_ENABLE();
    htim6.Instance = TIM6;
}

static void tim6_start(uint32_t prescaler, uint32_t period) {
    /* 此处不调用 HAL_TIM_Base_Init 或 HAL_TIM_Base_Stop，以免重置 CNT，
     * 改变嵌套调用共用 TIM6 时的单次计时行为。 */
    __HAL_TIM_SET_PRESCALER(&htim6, prescaler);
    __HAL_TIM_SET_AUTORELOAD(&htim6, period);
    /* HAL_TIM_GenerateEvent 会锁定句柄，重入时可能漏发更新事件（UG）。
     * 仅在此处沿用原来的无锁写法，直接写寄存器触发一次更新。 */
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
    /* 保留 ARR=ms*2 的原有行为，包括计数周期为 ARR+1 和 16 位溢出。 */
    tim6_start(42000U - 1U, ms * 2U);
    while (__HAL_TIM_GET_FLAG(&htim6, TIM_FLAG_UPDATE) == RESET) {}
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
}

uint8_t wait_ms(unsigned int ms) {
    tim6_start(42000U - 1U, ms * 2U);
    /* 原实现的返回值不确定，原项目中没有调用此函数的代码。 */
    return 0U;
}
