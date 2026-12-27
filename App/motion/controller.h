#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include "motion.h"
#include "scurve.h"

/* 状态机持有此状态，控制器仅在指定阶段更新反馈与输出。 */
typedef struct {
    MotionCfg cfg;
    uint8_t inited;
    YawTracker yaw;

    Pose pose;
    float locked_yaw; /* 置零后的全局目标航向，仅在主动转向验收成功后更新 */

    /* 当前段 */
    MotionPhase phase;
    float tgt_x, tgt_y, tgt_yaw;

    /* 平移段：目标方向 + 里程闭环 */
    float ux_w, uy_w;     /* 目标方向（世界系单位向量） */
    float arc_k;          /* 弧线曲率（有符号 1/mm，κ=扫角/弧长）；0 = 直线 */
    float prog_mm;        /* 沿目标方向已走（里程计实测） */
    float lat_mm;         /* 垂直目标方向的累计偏移 mm；反馈修正 */
    SCurve curve;
    float path_trim, mm_s_per_rpm, filtered_de;
    float x_scale;        /* 本段车体 X 轴标定倍率，规划、混控与里程计保持一致 */
    float brake_cross, brake_w, brake_band;
    uint32_t settle_ms;
#if ENABLE_TELEOP
    float planned_mm_s, controlled_mm_s;
#endif
    float v_now_rpm;      /* 当前速度（加减速斜率限幅后） */
    uint32_t move_ms;     /* 平移段已跑时间（ms） */
    uint32_t total_ms;    /* 整段（含 settle / 重试）已跑 */
    uint32_t settle_left; /* PH_SETTLE 剩余 ms */
    uint32_t timeout_ms;  /* 本段整段超时上限 ms */
    float pid_err;        /* 本拍航向误差 */
    float pid_last;       /* 上一拍 pid_err，给 D 项算 de */
    float pid_out;        /* 本拍 PID 输出 */
    float pid_i;          /* I 项累加量 */
    float turn_lim;       /* 本段生效的转向限幅 rpm（MoveCmd.rpm 优先） */
    uint8_t retries, translating, quiet_ticks, recovering, longitudinal, strafing;
    uint32_t attempt_ms, stopped_ms;
    float center_x, center_y;
    MoveResult res;
} MotionState;

void pid_reset(MotionState* m, uint8_t wrap);
void pid_step(MotionState* m, float out_limit, uint8_t wrap);
void controller_track(MotionState* m, OdomDelta world, Pose previous);
void controller_move(MotionState* m);
int controller_turn(MotionState* m);

#endif
