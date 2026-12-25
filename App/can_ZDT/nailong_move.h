#ifndef __NAILONG_MOVE_H
#define __NAILONG_MOVE_H
#include "Emm_V5.h"
#include <stdint.h>

/* 先用 4 个时隙查询 CPOS，再按相同顺序发送 4 帧速度指令，每个时隙 1 ms。 */
#define WHEEL_POLL_LEAD_S 0.004f

/* 运动结束后可用调试器查看，索引顺序与 WHEEL_ADDR 一致。
 * 所有数值均按车轮的逻辑方向表示，仅当 valid=1 时反馈有效。 */
#define WHEEL_TRACE_LENGTH 256U
typedef struct {
    uint32_t ms;
    int16_t target[4], command[4];
    float delayed_target[4], measured[4];
    float lag_ms;
    uint8_t valid;
} WheelTrace;
extern volatile WheelTrace wheel_trace[WHEEL_TRACE_LENGTH];
extern volatile uint32_t wheel_trace_count;

float wheel_lag_s(void);
void set_accel(int a_in);
void set_wheel_limit(uint16_t rpm);
void car_move_braking(int v_x, int v_y, int w, int max_drop);
void car_move(int v_x, int v_y, int w);

#endif
