#include "planner.h"
#include "chassis_config.h"
#include <math.h>

typedef struct {
    uint16_t rpm, settle_ms;
    float accel, decel, up_jerk, down_jerk;
} PathLimits;

static PathLimits path_limits(const MotionCfg* cfg, MotionProfile profile) {
    switch (profile) {
    case PROFILE_PRECISION: return (PathLimits){100, 200, 600, 500, 2500, 2000};
    case PROFILE_ARC_FAST: return (PathLimits){200, 100, 2000, 1000, 10000, 4000};
    case PROFILE_NORMAL: return (PathLimits){180, 150, 1000, 540, 5000, 1600};
    case PROFILE_SPRINT: return (PathLimits){250, 150, 2100, 815, 12000, 2300};
    case PROFILE_FAST: return (PathLimits){300, 150, 2100, 880, 12000, 2500};
    default:
        return (PathLimits){cfg->default_rpm, cfg->settle_ms,        cfg->accel_mm_s2,
                            cfg->decel_mm_s2, cfg->accel_jerk_mm_s3, cfg->decel_jerk_mm_s3};
    }
}

/* 根据指令指定的路径几何参数一次性选定速度模式。
 * 制动过程中保持加速度和加加速度上限不变。 */
MotionProfile select_profile(const MotionCfg* cfg, const MoveCmd* cmd, float length) {
    if (cmd->profile != PROFILE_AUTO)
        return cmd->profile;
    if (length <= cfg->auto_precision_mm || (cmd->arc_deg && cmd->arc_r_mm <= cfg->auto_radius_mm))
        return PROFILE_PRECISION;
    if (cmd->arc_deg)
        return PROFILE_ARC_FAST;
    if (!cmd->dx_mm) {
        if (cfg->auto_fast_mm && length >= cfg->auto_fast_mm)
            return PROFILE_FAST;
        if (cfg->auto_sprint_mm && length >= cfg->auto_sprint_mm)
            return PROFILE_SPRINT;
    }
    return PROFILE_NORMAL;
}

/* 仅检查不依赖实时位姿的约束，路线预检和直接提交共用。 */
MotionStatus planner_validate(const MotionCfg* cfg, const MoveCmd* cmd) {
    if (!cmd || (unsigned)cmd->mode > MOVE_TO_YAW || (unsigned)cmd->profile > PROFILE_ARC_FAST
        || (cmd->profile == PROFILE_ARC_FAST && !cmd->arc_deg) || cmd->rpm > cfg->wheel_max_rpm
        || !isfinite(cmd->dx_mm) || !isfinite(cmd->dy_mm) || !isfinite(cmd->dyaw_deg)
        || !isfinite(cmd->arc_deg) || !isfinite(cmd->arc_r_mm) || !isfinite(cmd->target.x_mm)
        || !isfinite(cmd->target.y_mm) || !isfinite(cmd->target.yaw_deg)
        || fabsf(cmd->dyaw_deg) > 1000000.0f)
        return MOTION_ERR_RANGE;
    if (cmd->mode != MOVE_RELATIVE
        && (cmd->dx_mm || cmd->dy_mm || cmd->dyaw_deg || cmd->arc_deg || cmd->arc_r_mm))
        return MOTION_ERR_RANGE;
    if (cmd->arc_deg) {
        const float length = cmd->arc_r_mm * fabsf(cmd->arc_deg * D2R);
        if (cmd->dx_mm || cmd->dy_mm || cmd->dyaw_deg || !isfinite(length) || length < 0.5f
            || !isfinite(1.0f / cmd->arc_r_mm))
            return MOTION_ERR_RANGE;
    } else if ((cmd->dx_mm || cmd->dy_mm) && cmd->dyaw_deg) {
        return MOTION_ERR_RANGE;
    }
    return MOTION_OK;
}

/* 调用前已完成静态校验。按位姿快照规划，计算期间允许中断。 */
MotionStatus planner_build(
    MotionPlan* plan, const MotionCfg* cfg, const MoveCmd* cmd, Pose start, float locked_yaw) {
    const int point = cmd->mode == MOVE_TO_XY;
    const float a   = remainderf(locked_yaw, 360.0f) * D2R;
    const float c = cosf(a), s = sinf(a);
    /* 按锁定航向逆旋转，仅用于选速、轮速约束和规划。验收始终使用原世界坐标。 */
    MoveCmd local;
    float world_dist = 0;
    if (point) {
        const float x = cmd->target.x_mm - start.x_mm;
        const float y = cmd->target.y_mm - start.y_mm;
        world_dist    = hypotf(x, y);
        local         = *cmd;
        local.dx_mm   = x * c + y * s;
        local.dy_mm   = y * c - x * s;
        /* 消除直角旋转的浮点尾差，保留纯前后/横移的选速规则。 */
        if (world_dist >= 1 && fabsf(local.dx_mm) < 0.001f)
            local.dx_mm = 0;
        if (world_dist >= 1 && fabsf(local.dy_mm) < 0.001f)
            local.dy_mm = 0;
        cmd = &local;
    }

    const float dist  = hypotf(cmd->dx_mm, cmd->dy_mm);
    const int is_arc  = cmd->arc_deg != 0;
    const int transl  = point ? world_dist > cfg->dist_tol_mm : (dist >= 0.5f || is_arc);
    const float sweep = cmd->arc_deg * D2R;
    const float arc_L = is_arc ? cmd->arc_r_mm * fabsf(sweep) : 0;
    if (!isfinite(world_dist) || !isfinite(dist))
        return MOTION_ERR_RANGE;
    const MotionProfile profile =
        transl ? select_profile(cfg, cmd, is_arc ? arc_L : dist) : PROFILE_DEFAULT;
    const PathLimits limits = path_limits(cfg, profile);
    const float ux          = is_arc || !transl ? 0 : cmd->dx_mm / dist;
    const float uy          = is_arc || !transl ? 1 : cmd->dy_mm / dist;
    SCurve curve            = {0};
    float mm_s_per_rpm      = 0;
    /* 两轴位移比小于试车路线的 1:5 时，线性过渡到纯轴标定。
     * 避免上段微小残差让近似横移的长距离航点突然切换整段增益。 */
    const float ax = fabsf(cmd->dx_mm), ay = fabsf(cmd->dy_mm);
    const float blend        = transl && !is_arc ? fminf(1, 5 * fminf(ax, ay) / fmaxf(ax, ay)) : 0;
    const float x_scale      = 1 + blend * (ODOM_DIAGONAL_X_SCALE - 1);
    const float gain_x       = ODOM_GAIN_X * x_scale;
    const uint16_t settle_ms = transl ? limits.settle_ms : cfg->settle_ms;
    uint32_t timeout_ms = settle_ms + cfg->retry_max * (RETRY_MS + settle_ms + STOP_TIMEOUT_MS);
    if (transl) {
        const float rpm  = cmd->rpm ? cmd->rpm : fminf(limits.rpm, cfg->wheel_max_rpm);
        const float gain = is_arc ? ODOM_GAIN_Y : gain_x * ux * ux + ODOM_GAIN_Y * uy * uy;
        mm_s_per_rpm     = MM_S_PER_RPM * gain;
        /* 按理论轮速分配中转速最高的车轮预留速度余量。 */
        const float mix = is_arc ? hypotf(1 / ODOM_GAIN_X, 1 / ODOM_GAIN_Y)
                                 : fabsf(ux) / gain_x + fabsf(uy) / ODOM_GAIN_Y;
        float speed     = fminf(rpm * mm_s_per_rpm, cfg->wheel_max_rpm * MM_S_PER_RPM / mix);
        if (is_arc)
            speed = fminf(speed, sqrtf(limits.accel * cmd->arc_r_mm));
        const uint32_t ramp = cmd->ramp_ms ? cmd->ramp_ms : cfg->ramp_ms;
        const float accel   = ramp ? fminf(limits.accel, speed * 1000 / ramp) : limits.accel;
        if (!scurve_plan(
                &curve, is_arc ? arc_L : dist, speed, accel, limits.decel, limits.up_jerk,
                limits.down_jerk))
            return MOTION_ERR_RANGE;
        /* 曲线毫秒计数和自动超时都必须能用 uint32_t 表示。 */
        const float duration_ms = ceilf(curve.duration_s * 1000.0f);
        if (!isfinite(duration_ms) || duration_ms >= (float)UINT32_MAX)
            return MOTION_ERR_RANGE;
        const uint32_t duration = (uint32_t)duration_ms;
        if (duration > UINT32_MAX - timeout_ms - MOVE_TIMEOUT_MARGIN_MS)
            return MOTION_ERR_RANGE;
        timeout_ms =
            cmd->timeout_ms ? cmd->timeout_ms : duration + timeout_ms + MOVE_TIMEOUT_MARGIN_MS;
    }

    /* 弧线：扫角 sweep，弧长 L=r|sweep|，曲率 κ=sweep/L。
     * 切线 dir_b=(−sinψ,cosψ), ψ=κs（ψ=0 沿车头 +y）
     * 终点偏移 = ∫dir ds = ((cosψ−1)/κ, sinψ/κ) */
    const float arc_k = is_arc ? copysignf(1.0f / cmd->arc_r_mm, sweep) : 0.0f;
    float step_x      = cmd->dx_mm;
    float step_y      = cmd->dy_mm;
    if (is_arc) {
        step_x = (cosf(sweep) - 1.0f) / arc_k;
        step_y = sinf(sweep) / arc_k;
    }
    *plan = (MotionPlan){
        .curve        = curve,
        .profile      = profile,
        .settle_ms    = settle_ms,
        .timeout_ms   = timeout_ms,
        .translating  = transl,
        .longitudinal = transl && !is_arc && !cmd->dx_mm,
        .strafing     = transl && !is_arc && !cmd->dy_mm,
        .x_scale      = x_scale,
        .mm_s_per_rpm = mm_s_per_rpm,
        .arc_k        = arc_k,
        .ux_w         = ux * c - uy * s,
        .uy_w         = ux * s + uy * c,
        .step_x       = step_x * c - step_y * s,
        .step_y       = step_x * s + step_y * c,
        .center_dx    = is_arc ? -c / arc_k : 0,
        .center_dy    = is_arc ? -s / arc_k : 0,
    };
    return MOTION_OK;
}
