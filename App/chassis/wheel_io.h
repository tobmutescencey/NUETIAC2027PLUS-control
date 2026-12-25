#ifndef WHEEL_IO_H
#define WHEEL_IO_H

#include <stdint.h>

/* 逻辑轮号 0–3，前进为正，编码器每圈 65536 个计数。 */
void wheel_set_rpm(unsigned index, int rpm, uint8_t acceleration);
void wheel_request_positions(void);
void wheel_clear_samples(void);
/* 原子取走本轮位置和毫秒时间戳，四轮均有新样本时返回 1。 */
uint8_t wheel_take_samples(int32_t sample[4], uint32_t stamp[4], uint32_t* now);

#endif
