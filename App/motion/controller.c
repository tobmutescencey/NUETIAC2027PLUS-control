#include "controller.h"
#include "chassis_config.h"
#include "nailong_move.h"
#include <math.h>

#define TURN_MIN_RPM 1.0f  /* 原地转向未到位时的最小轮速 */
#define YAW_I_MAX    20.0f /* I项输出限幅 rpm（防积分 windup） */
#define ALONG_KP     7.0f  /* 每毫米跟踪误差对应的速度修正量（mm/s） */

void controller_track(MotionState* m, OdomDelta world, Pose previous) {
    const float wx = world.dx_mm, wy = world.dy_mm;
    if (m->arc_k) {
        /* 逐次累加采样间的角度变化，得到实际扫过的角度，支持负角度和多圈圆弧。
         * 径向位移不计入弧线进度。 */
        const float x = previous.x_mm - m->center_x;
        const float y = previous.y_mm - m->center_y;
        m->prog_mm += atan2f(x * wy - y * wx, x * (x + wx) + y * (y + wy)) / m->arc_k;
    } else {
        m->prog_mm += wx * m->ux_w + wy * m->uy_w;
        m->lat_mm += -wx * m->uy_w + wy * m->ux_w;
    }
}

void pid_reset(MotionState* m, uint8_t wrap) {
    const float e  = m->tgt_yaw - m->pose.yaw_deg;
    m->pid_err     = wrap ? wrap180(e) : e;
    m->pid_last    = m->pid_err;
    m->pid_out     = 0.0f;
    m->pid_i       = 0.0f;
    m->filtered_de = 0.0f;
}

/* 航向 PID*/
void pid_step(MotionState* m, float out_limit, uint8_t wrap) {
    const float e     = m->tgt_yaw - m->pose.yaw_deg;
    m->pid_err        = wrap ? wrap180(e) : e;
    const float de    = m->pid_err - m->pid_last;
    const float alpha = TICK_MS / (m->cfg.yaw_d_filter_ms + TICK_MS);
    m->filtered_de += alpha * ((wrap ? wrap180(de) : de) - m->filtered_de);
    const float d = m->filtered_de * m->cfg.yaw_kd;
    m->pid_last   = m->pid_err;
    if (wrap) {
        /* 仅当积分增量不会使输出进一步饱和时才积分。 */
        const float di     = m->pid_err * m->cfg.yaw_ki * ((float)TICK_MS / 1000.0f);
        const float demand = m->pid_err * m->cfg.yaw_kp + d + m->pid_i + di;
        if ((di > 0 && demand <= out_limit) || (di < 0 && demand >= -out_limit))
            m->pid_i += di;
        if (m->pid_i > YAW_I_MAX)
            m->pid_i = YAW_I_MAX;
        else if (m->pid_i < -YAW_I_MAX)
            m->pid_i = -YAW_I_MAX;
    }
    float out = m->pid_err * m->cfg.yaw_kp + d + (wrap ? m->pid_i : 0.0f);
    if (out > out_limit)
        out = out_limit;
    else if (out < -out_limit)
        out = -out_limit;
    m->pid_out = out;
}

static float lat_cmd(const MotionState* m) {
    float v = -m->cfg.lat_kp * m->lat_mm;
    if (v > m->cfg.lat_max_rpm)
        v = m->cfg.lat_max_rpm;
    else if (v < -m->cfg.lat_max_rpm)
        v = -m->cfg.lat_max_rpm;
    return v;
}

/* 只平滑小幅修正。大偏差时最多滞后 1.5 RPM，换向时不沿用旧方向。 */
static float filter_trim(float rpm, float previous) {
    if (rpm * previous <= 0)
        previous = 0;
    const float lag = 0.75f * (rpm - previous);
    return rpm - fmaxf(-1.5f, fminf(1.5f, lag));
}

static float soften_trim(float rpm, float band) {
    return copysignf(fmaxf(0, fabsf(rpm) - band), rpm);
}

/* 横移和斜行制动时，交替偏差相互抵消，持续同向的偏差逐拍恢复纠偏能力。 */
static float brake_cross_correction(MotionState* m, float cross, float limit) {
    if (cross * m->brake_cross <= 0)
        m->brake_band = 0.8f;
    else
        m->brake_band = fmaxf(0, m->brake_band - 0.10f);
    const float step = 0.3f * (cross - m->brake_cross);
    m->brake_cross += fmaxf(-1.0f, fminf(1.0f, step));

    /* 不沿旧方向推车，也不让滤波值超过当前需求或制动限幅。 */
    const float filtered = soften_trim(m->brake_cross, m->brake_band);
    if (cross * filtered <= 0)
        return 0;
    return copysignf(fminf(limit, fminf(fabsf(cross), fabsf(filtered))), cross);
}

void controller_move(MotionState* m) {
    const float t = m->move_ms * 0.001f;
    /* 将反馈误差对齐到编码器采样时刻。
     * 用该时刻的规划位置与实测位置比较，避免制动时根据过时的位置反复修正。 */
    const CurvePoint sample   = scurve_sample(&m->curve, t + 0.5f * TICK_S);
    const CurvePoint observed = scurve_sample(&m->curve, t - ODOM_DELAY_S - wheel_lag_s());
    const int straight        = m->longitudinal && !m->res.correction_mm;
    const int fast            = straight && m->res.profile == PROFILE_FAST;
    const int fast_arc        = m->res.profile == PROFILE_ARC_FAST;
    const int sprint          = straight && m->res.profile == PROFILE_SPRINT;
    if (odom_age_ms() < TICK_MS) {
        const float error  = observed.position - m->prog_mm;
        const float target = (fast ? 6.0f : ALONG_KP) * error;
        m->path_trim += 0.25f * (target - m->path_trim);
    }
    const float brake = fmaxf(0, fminf(1, (t - m->curve.brake_start_s) / m->curve.down.duration_s));
    const float fade  = brake * brake * (3 - 2 * brake);
    /* 提速直线段给负载引起的跟踪误差留出修正空间，仍受峰值和制动限速约束。 */
    const float trim_limit = ((fast || fast_arc) ? 0.22f
                              : sprint           ? 0.16f
                                                 : 0.08f)
                           * sample.velocity;
    const float trim  = fmaxf(-trim_limit, fminf(trim_limit, m->path_trim));
    const float speed = fminf(m->curve.peak, sample.velocity + trim);
#if ENABLE_TELEOP
    m->planned_mm_s = sample.velocity;
    m->controlled_mm_s = speed;
#endif
    m->v_now_rpm      = speed / m->mm_s_per_rpm;
    if (m->arc_k != 0.0f) {
        const float lead    = sample.position - observed.position;
        const float tangent = m->tgt_yaw * D2R + m->arc_k * (m->prog_mm + lead);
        m->ux_w             = -sinf(tangent);
        m->uy_w             = cosf(tangent);
        const float radius  = hypotf(m->pose.x_mm - m->center_x, m->pose.y_mm - m->center_y);
        m->lat_mm           = 1.0f / m->arc_k - copysignf(radius, m->arc_k);
    }
    const float yaw = m->pose.yaw_deg * D2R;
    const float c = cosf(yaw), s = sinf(yaw);
    const float ux   = c * m->ux_w + s * m->uy_w;
    const float uy   = c * m->uy_w - s * m->ux_w;
    const float gain = m->mm_s_per_rpm / MM_S_PER_RPM;
    /* 制动时，横向和航向修正的限幅比例从当前轮速的 25% 逐步降至 15%。 */
    const float limit      = (0.25f - 0.10f * fade) * m->v_now_rpm;
    const int strafe_brake = m->strafing && !m->res.correction_mm && t >= m->curve.brake_start_s;
    const int diagonal     = !m->longitudinal && !m->strafing && !m->arc_k && !m->res.correction_mm;
    const int diagonal_brake = diagonal && t >= m->curve.brake_start_s;
    float v_lat              = fmaxf(-limit, fminf(limit, lat_cmd(m)));
    /* 斜行时 X、Y 都含主速度，只在路径法向上平滑纠偏。 */
    if (diagonal_brake)
        v_lat = brake_cross_correction(m, v_lat, limit);
    pid_step(m, fminf(limit, m->cfg.yaw_max_rpm), 1);
    /* 仅约束原始前后直线段，提速与快速档标称每拍降约 3 和 3.2 RPM，保留反馈余量。 */
    int max_drop = 0;
    if (straight && t >= m->curve.brake_start_s)
        max_drop =
            (fast || sprint) ? 5 : (int)ceilf(m->curve.down.accel * TICK_S / m->mm_s_per_rpm) + 1;
    /* 普通档每拍标称降约 2 RPM，标定变化跨过取整边界时仍保持 3 RPM 上限。 */
    if (m->res.profile == PROFILE_NORMAL && max_drop > 3)
        max_drop = 3;
    float vx = (ux * m->v_now_rpm - uy * v_lat) * gain / (ODOM_GAIN_X * m->x_scale);
    float vy = (uy * m->v_now_rpm + ux * v_lat) * gain / ODOM_GAIN_Y;
    float w  = m->pid_out * (float)m->cfg.yaw_sign;
    /* 纯横移的垂直修正作用在车体 Y 轴，不能平滑主运动 X 轴。 */
    if (diagonal_brake || strafe_brake || ((fast || sprint) && max_drop)) {
        m->brake_w       = filter_trim(w, m->brake_w);
        const float u    = fmaxf(0, fminf(1, (75.0f - m->v_now_rpm) / 35.0f));
        const float tail = u * u * (3 - 2 * u);
        if (strafe_brake) {
            vy = brake_cross_correction(m, vy, limit);
        } else if (fast || sprint) {
            const float band = fast ? 0.85f : 0.75f;
            m->brake_cross   = filter_trim(vx, m->brake_cross);
            vx               = soften_trim(m->brake_cross, band + (0.85f - band) * tail);
        }
        w = soften_trim(m->brake_w, 0.30f + 0.60f * tail);
    } else {
        m->brake_cross = diagonal ? v_lat : (m->strafing ? vy : vx);
        m->brake_w     = w;
    }
    car_move_braking((int)roundf(vx), (int)roundf(vy), (int)roundf(w), max_drop);
    /* 快速直行和快速弧线达到峰值后无法再提速。里程落后超过 10 ms 时，适当放慢
     * 规划进度，每拍最多让出半拍。控制周期和整段超时仍按实际时间计。 */
    uint32_t advance_ms = TICK_MS;
    if ((fast || fast_arc) && speed >= m->curve.peak && odom_age_ms() < TICK_MS) {
        const float lag_ms = (observed.position - m->prog_mm) * 1000 / m->curve.peak;
        advance_ms -= (uint32_t)fminf(TICK_MS / 2, fmaxf(0, lag_ms - TICK_MS * 0.5f));
    }
    m->move_ms += advance_ms;
}

int controller_turn(MotionState* m) {
    pid_step(m, m->turn_lim, 0);
    int w = (int)(m->pid_out * (float)m->cfg.yaw_sign);
    if (fabsf(m->pid_err) > m->cfg.yaw_tol_deg && w > -(int)TURN_MIN_RPM && w < (int)TURN_MIN_RPM)
        w = (m->pid_err > 0.0f ? (int)TURN_MIN_RPM : -(int)TURN_MIN_RPM) * (int)m->cfg.yaw_sign;
    return w;
}
