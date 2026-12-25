#ifndef NAILONG_SCURVE_H
#define NAILONG_SCURVE_H

/* 从静止出发并以静止结束的标量路径，单位为毫米和秒。加速段和减速段
 * 各含两个等时长的变加速度阶段，中间可插入恒加速度阶段。 */
typedef struct {
    float jerk_s, duration_s, accel;
} CurveRamp;

typedef struct {
    CurveRamp up, down;
    float distance, peak, brake_start_s, duration_s;
} SCurve;

typedef struct {
    float position, velocity, acceleration;
} CurvePoint;

int scurve_plan(
    SCurve* curve, float distance, float speed, float accel, float decel, float accel_jerk,
    float brake_jerk);
CurvePoint scurve_sample(const SCurve* curve, float seconds);
#endif
