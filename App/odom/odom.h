#ifndef ODOM_H
#define ODOM_H

#include <stdint.h>

/* 1500 mm 指令实测：前进 1450 mm，左移 1315 mm。两轴独立标定。 */
#define ODOM_GAIN_Y 1.034333f
#define ODOM_GAIN_X 1.005572f
/* 斜行时车体横向位移相对纯横移的试标定系数，1.0f 恢复原标定。 */
#define ODOM_DIAGONAL_X_SCALE 1.0f

/* 指令和反馈使用相同的车轮逻辑顺序和安装方向符号。 */
extern const uint8_t WHEEL_ADDR[4];
extern const int8_t WHEEL_SIGN[4];

/* 里程计 */
typedef struct {
    float dx_mm;                       /* 车体系：car_move 的 vx 轴方向 */
    float dy_mm;                       /* 车体系：vy 轴方向 */
} OdomDelta;

void odom_init(void);
void odom_set_limit(uint16_t rpm);
void odom_tick(void);                  /* 20ms：发读请求 + 结算（TIM4 中断里，motion_tick 之前） */
uint8_t odom_take_delta(OdomDelta* d); /* 1 = 取到一份新增量；0 = 还没有 */
uint8_t odom_ready(void);              /* 四轮都收到了基线 */
uint32_t odom_age_ms(void);            /* 距上次成功结算的 ms；没结算过 = 0xFFFFFFFF */
uint8_t odom_wheel_rpm(float out[4]);  /* 每轮实测轮速 rpm（前进为正），索引同 WHEEL_ADDR；1 = 有效 */

#endif
