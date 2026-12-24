#ifndef APP_IRQ_H
#define APP_IRQ_H

/* TIM4 50ms 控制节拍：常驻中断，motion_tick() 在里面跑 */
void app_irq_init(void);

#endif
