#include "board_hal.h" // Device header

void Switch_Init(void) {
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOC, &gpio);
}

uint8_t switch_pressed(void) { return (uint8_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9); }
