#ifndef __NAILONG_MOVE_H
#define __NAILONG_MOVE_H
#include <stdint.h>

#if ENABLE_WHEEL_TRACE
# define WHEEL_TRACE_LENGTH 256U
typedef struct {
    uint32_t ms;
    int16_t target[4], command[4];
    float delayed_target[4], measured[4];
    float lag_ms;
    uint8_t valid;
} WheelTrace;
extern volatile WheelTrace wheel_trace[WHEEL_TRACE_LENGTH];
extern volatile uint32_t wheel_trace_count;
#endif

float wheel_lag_s(void);
void set_accel(int a_in);
void set_wheel_limit(uint16_t rpm);
void car_move_braking(int v_x, int v_y, int w, int max_drop);
void car_move(int v_x, int v_y, int w);

#endif
