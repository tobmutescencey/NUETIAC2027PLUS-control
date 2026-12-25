#include "scurve.h"
#include <math.h>

static CurveRamp ramp(float v, float a, float j) {
    const float peak_a = fminf(a, sqrtf(v * j));
    const float tj     = peak_a / j;
    return (CurveRamp){tj, tj + v / peak_a, peak_a};
}

/* 每段对称加速或减速过程的位移为 v*T/2，其中包含两个加加速度非零的阶段。
 * 求出总路径长度足以完成加速和减速时可达到的最高速度。 */
int scurve_plan(
    SCurve* p, float distance, float speed, float accel, float decel, float accel_jerk,
    float brake_jerk) {
    if (!p || !isfinite(distance) || !isfinite(speed) || !isfinite(accel) || !isfinite(decel)
        || !isfinite(accel_jerk) || !isfinite(brake_jerk))
        return 0;
    if (!(distance > 0 && speed > 0 && accel > 0 && decel > 0 && accel_jerk > 0 && brake_jerk > 0))
        return 0;
    float lo = 0, hi = speed, v = speed;
    for (int i = 0; i < 24; ++i) {
        const CurveRamp up   = ramp(v, accel, accel_jerk);
        const CurveRamp down = ramp(v, decel, brake_jerk);
        if (0.5f * v * (up.duration_s + down.duration_s) <= distance) {
            lo = v;
            if (i == 0)
                break;
        } else {
            hi = v;
        }
        v = 0.5f * (lo + hi);
    }
    if (!(lo > 0))
        return 0;
    p->peak                = lo;
    p->distance            = distance;
    p->up                  = ramp(lo, accel, accel_jerk);
    p->down                = ramp(lo, decel, brake_jerk);
    const float braking_mm = 0.5f * lo * p->down.duration_s;
    const float cruise_mm  = fmaxf(0, distance - braking_mm - 0.5f * lo * p->up.duration_s);
    p->brake_start_s       = p->up.duration_s + cruise_mm / lo;
    p->duration_s          = p->brake_start_s + p->down.duration_s;
    return isfinite(p->duration_s) && p->duration_s > 0 && p->duration_s < 4000000.0f;
}

static CurvePoint rising(CurveRamp r, float v, float t) {
    const float j = r.accel / r.jerk_s;
    if (t < r.jerk_s)
        return (CurvePoint){j * t * t * t / 6, j * t * t / 2, j * t};
    if (t < r.duration_s - r.jerk_s) {
        const float u = t - 0.5f * r.jerk_s;
        return (CurvePoint){r.accel * (0.5f * u * u + r.jerk_s * r.jerk_s / 24), r.accel * u,
                            r.accel};
    }
    const float left = r.duration_s - t;
    return (CurvePoint){v * (0.5f * r.duration_s - left) + j * left * left * left / 6,
                        v - j * left * left / 2, j * left};
}

CurvePoint scurve_sample(const SCurve* p, float t) {
    if (t <= 0)
        return (CurvePoint){0};
    if (t >= p->duration_s)
        return (CurvePoint){p->distance, 0, 0};
    if (t < p->up.duration_s)
        return rising(p->up, p->peak, t);
    if (t < p->brake_start_s)
        return (CurvePoint){p->peak * (t - 0.5f * p->up.duration_s), p->peak, 0};
    /* 将时间反向即可得到制动曲线，减速度和加加速度可独立设置。 */
    CurvePoint b = rising(p->down, p->peak, p->duration_s - t);
    return (CurvePoint){p->distance - b.position, b.velocity, -b.acceleration};
}
