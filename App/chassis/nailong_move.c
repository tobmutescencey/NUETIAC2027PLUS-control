#include "nailong_move.h"
#include "control_config.h"
#include "odom.h"
#include "stm32f4xx_hal.h"
#include "wheel_io.h"
#include <math.h>
#include <stdlib.h>

/* 四轮底盘的驱动层 */
static uint8_t acceleration = DEFAULT_WHEEL_ACCEL;

static int wheel_limit = DEFAULT_WHEEL_RPM_LIMIT;
void set_wheel_limit(uint16_t rpm) { wheel_limit = rpm; }

/* 每轮速度外环 PI。积分量随目标转速下降，避免巡航补偿残留到停车。 */
#define WHEEL_SYNC_KP      0.20f
#define WHEEL_SYNC_KI      1.00f /* rpm/(rpm·s) */
#define WHEEL_SYNC_GATE    25.0f /* |err| 小于它才积分，rpm */
#define WHEEL_SYNC_MAX_RPM 30.0f /* 修正量限幅，rpm */

/* 反馈修正前先等比例缩放各轮目标转速，再限制反馈修正量。 */
static void limit_speeds(int speed[5]) {
    float peak = (float)wheel_limit;
    for (int i = 1; i <= 4; ++i)
        peak = fmaxf(peak, fabsf((float)speed[i]));
    if (peak > wheel_limit) {
        for (int i = 1; i <= 4; ++i)
            speed[i] = (int)roundf((float)speed[i] * wheel_limit / peak);
    }
}

typedef struct {
    int prev, older, oldest;
    float integral, error, trim;
} WheelPI;

static WheelPI pi[4];

/* 根据已发送转速指令的变化率估算执行器的额外滞后。对一阶车轮模型，
 * 指令转速 − 反馈转速 ≈ 滞后时间 × dRPM/dt。仅在指令变化时更新估计，
 * 避免匀速时的稳态负载影响估算。 */
static float lag_cross, lag_energy;
static struct {
    uint32_t ms;
    int16_t rpm[4];
} history[3];
static unsigned slot;
float wheel_lag_s(void) {
    if (lag_energy < 16.0f)
        return 0;
    return fmaxf(0, fminf(0.08f, TICK_S * lag_cross / lag_energy));
}
#if ENABLE_WHEEL_TRACE
volatile WheelTrace wheel_trace[WHEEL_TRACE_LENGTH];
volatile uint32_t wheel_trace_count;
#endif

static float clip(float x, float limit) { return fmaxf(-limit, fminf(limit, x)); }

/* 第 k 拍使用第 k−2 拍到第 k−1 拍两次查询之间的位置增量。
 * 每个车轮的查询帧比对应的速度帧早 4 个时隙，因此该增量的前 4 ms
 * 对应第 k−3 拍的指令，后 16 ms 对应第 k−2 拍的指令。 */
static int track_wheel(WheelPI* w, int ref, float measured, int valid, float* delayed) {
    const float previous_fraction = WHEEL_POLL_LEAD_S / TICK_S;
    *delayed                      = w->older + previous_fraction * (w->oldest - w->older);
    const float expected          = *delayed;
    const float cap               = fminf(WHEEL_SYNC_MAX_RPM, 0.15f * fabsf((float)ref));
    if (ref == 0 || (float)ref * w->prev <= 0) {
        *w = (WheelPI){0};
    } else {
        if (abs(ref) < abs(w->prev))
            w->integral *= (float)ref / w->prev;
        float demand = 0;
        if (valid && ref * expected > 0 && ref * measured > 0) {
            /* 对时间对齐后的误差做低通滤波（时间常数 40 ms）。
             * 加速和减速期间比例项始终生效。 */
            const float raw = expected - measured;
            w->error += (TICK_S / (0.04f + TICK_S)) * (raw - w->error);
            const float prop = WHEEL_SYNC_KP * w->error;
            /* 巡航时充分积分以补偿持续的负载误差。加减速时，
             * 转速变化越快，瞬态跟踪误差对积分的影响越小。 */
            const float slope = w->older - w->oldest;
            const float di    = WHEEL_SYNC_KI * w->error * TICK_S / (1 + slope * slope);
            const float next  = prop + w->integral + di;
            if (fabsf(raw) < WHEEL_SYNC_GATE
                && ((di > 0 && next <= cap && ref + next <= wheel_limit)
                    || (di < 0 && next >= -cap && ref + next >= -wheel_limit)))
                w->integral = clip(w->integral + di, cap);
            demand = prop + w->integral;
        } else {
            /* 反馈缺失时，避免修正量继续增大。 */
            w->error = 0;
            w->integral *= 0.8f;
            demand = w->integral;
        }
        /* 每拍修正量的变化不超过 1 RPM，停车时跳过此限制。 */
        w->trim = clip(w->trim + clip(demand - w->trim, 1.0f), cap);
    }
    w->oldest = w->older;
    w->older  = w->prev;
    w->prev   = ref;
    return ref + (int)roundf(w->trim);
}

/* 直线纵向制动时，PI 和取整后再限制四轮平均速度。四轮加相同偏移，
 * 保留航向、横移差速。零速、换向和混合方向不经过该限制。 */
static void limit_braking(int speed[5], int dir, int max_drop) {
    const int16_t* previous = history[(slot + 2) % 3].rpm;
    const int16_t* older    = history[(slot + 1) % 3].rpm;
    int last_drop           = 0;
    int delta = 0, low = -wheel_limit, high = wheel_limit;
    for (int k = 0; k < 4; ++k) {
        const int v = dir * speed[k + 1];
        if (v <= 0 || dir * previous[k] < 0)
            return;
        delta += v - dir * previous[k];
        last_drop += dir * (older[k] - previous[k]);
        if (-v > low)
            low = -v;
        if (wheel_limit - v < high)
            high = wheel_limit - v;
    }
    /* 四轮和以 1/4 RPM 表示平均转速。相邻两拍的降速量变化不超过 1 RPM，
     * 进入制动时先将上一拍的加速量归零。四轮统一偏移以保持纠偏差速。 */
    if (last_drop < 0)
        last_drop = 0;
    if (last_drop > 4 * max_drop)
        last_drop = 4 * max_drop;
    const int min_sum = last_drop > 4 ? last_drop - 4 : 0;
    const int max_sum = last_drop + 4 < 4 * max_drop ? last_drop + 4 : 4 * max_drop;
    int offset        = 0;
    if (-delta < min_sum)
        offset = -(delta + min_sum + 3) / 4;
    else if (-delta > max_sum)
        offset = (-delta - max_sum + 3) / 4;
    if (offset < low)
        offset = low;
    if (offset > high)
        offset = high;
    for (int i = 1; i <= 4; ++i)
        speed[i] += dir * offset;
}

void car_move(int v_x, int v_y, int w) { car_move_braking(v_x, v_y, w, 0); }

void car_move_braking(int v_x, int v_y, int w, int max_drop) {
    int speed[5];

    speed[1] = +v_x + v_y - w;
    speed[2] = -v_x + v_y + w;
    speed[3] = -v_x + v_y - w;
    speed[4] = +v_x + v_y + w;
    limit_speeds(speed);

    const uint32_t now = HAL_GetTick();
    float measured[4];
    const uint8_t valid = odom_wheel_rpm(measured);
    const uint32_t span = now - history[slot].ms;
#if ENABLE_WHEEL_TRACE
    WheelTrace row = {.ms = now, .valid = valid};
#endif
    if (!(v_x || v_y || w)) {
        lag_cross = lag_energy = 0;
    } else if (
        valid && span >= 3U * TICK_MS - SAMPLE_JITTER_MS
        && span <= 3U * TICK_MS + SAMPLE_JITTER_MS) {
        for (int k = 0; k < 4; ++k) {
            const float recent = history[(slot + 1) % 3].rpm[k];
            const float prior  = history[slot].rpm[k];
            const float dv     = recent - prior;
            if (fabsf(dv) < 1 || fabsf(dv) > 12 || recent * measured[k] <= 0)
                continue;
            const float aligned = recent - dv * WHEEL_POLL_LEAD_S / TICK_S;
            lag_cross += dv * (aligned - measured[k]);
            lag_energy += dv * dv;
        }
    }
    for (int k = 0; k < 4; ++k) {
        const int target = speed[k + 1];
        float delayed;
        speed[k + 1] = track_wheel(&pi[k], target, measured[k], valid, &delayed);
#if ENABLE_WHEEL_TRACE
        row.target[k]         = target;
        row.measured[k]       = measured[k];
        row.delayed_target[k] = delayed;
#endif
    }
    limit_speeds(speed);
    if (max_drop > 0 && v_y)
        limit_braking(speed, v_y > 0 ? 1 : -1, max_drop);
    for (int k = 0; k < 4; ++k) {
        history[slot].rpm[k] = speed[k + 1];
#if ENABLE_WHEEL_TRACE
        row.command[k] = speed[k + 1];
#endif
        wheel_set_rpm(k, speed[k + 1], acceleration);
    }
    history[slot].ms = now;
    slot             = (slot + 1) % 3;
#if ENABLE_WHEEL_TRACE
    row.lag_ms                                          = wheel_lag_s() * 1000;
    wheel_trace[wheel_trace_count % WHEEL_TRACE_LENGTH] = row;
    ++wheel_trace_count;
#endif
}

void set_accel(int a_in) { acceleration = (uint8_t)a_in; }
