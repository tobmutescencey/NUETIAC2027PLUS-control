#ifndef APP_IRQ_H
#define APP_IRQ_H

/* TIM4 20ms 控制节拍：常驻中断，motion_tick() 在里面跑 */
#include <stdint.h>
uint8_t app_irq_init(void);
#if ENABLE_TELEOP
void teleop_tick(void);
void teleop_poll(void);
#endif
extern volatile uint32_t control_max_cycles, control_overruns;

#endif
