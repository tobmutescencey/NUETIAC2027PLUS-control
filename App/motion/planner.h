#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include "motion.h"
#include "scurve.h"

typedef struct {
    SCurve curve;
    MotionProfile profile;
    uint16_t settle_ms;
    uint32_t timeout_ms; /* 转向时只含停稳和重试预算，提交时根据最新航向追加转动时间。 */
    uint8_t translating, longitudinal, strafing;
    float x_scale, mm_s_per_rpm;
    float arc_k, ux_w, uy_w;
    float step_x, step_y, center_dx, center_dy;
} MotionPlan;

MotionProfile select_profile(const MotionCfg* cfg, const MoveCmd* cmd, float length);
MotionStatus planner_validate(const MotionCfg* cfg, const MoveCmd* cmd);
MotionStatus planner_build(
    MotionPlan* plan, const MotionCfg* cfg, const MoveCmd* cmd, Pose start, float locked_yaw);

#endif
