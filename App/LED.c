#include "board_hal.h"

void LED_Toggle(void);

void LED_Init(void) {
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOF_CLK_ENABLE();
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin   = GPIO_PIN_9 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOF, &gpio);
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_8;
    HAL_GPIO_Init(GPIOA, &gpio);
    LED_Toggle();
}

void LED_Toggle0(void) { HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_9); }

void LED_Toggle1(void) { HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_10); }

void LED_Toggle(void) {
    HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_9);
    HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_10);
}

void LED_Toggle2(void) { HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_8); }
