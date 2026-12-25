#include "motion.h"
#include "can_zdt.h"
#include "imu.h"
#include "nailong_move.h"
#include "odom.h"
#include "scurve.h"
#include "stm32f4xx_hal.h"
#include <math.h>

#define TICK_MS              20U            /* 控制拍 ms；motion_tick 每拍一次 */
#define TURN_MIN_RPM         1.0f           /* 原地转向未到位时的最小轮速 */
#define IMU_MAX_AGE_MS       250U           /* IMU 航向帧超过 250 ms 未更新时报告 MOTION_ERR_IMU */
#define ODOM_STALE_MS        (3U * TICK_MS) /* 连续三拍未取得有效四轮位置则停轮 */
#define MM_S_PER_RPM         5.08f          /* 1rpm 对应轮缘线速 mm/s */
#define YAW_I_MAX            20.0f          /* I项输出限幅 rpm（防积分 windup） */
#define TICK_S               (TICK_MS * 0.001f)
#define ODOM_DELAY_S         (TICK_S + WHEEL_POLL_LEAD_S)
#define ALONG_KP             7.0f           /* 每毫米跟踪误差对应的速度修正量（mm/s） */
#define MIN_TURN_TIMEOUT     3000U          /* 转向段超时基数 ms */
#define TURN_TIMEOUT_PER_DEG 40U            /* 转向每度追加的超时 ms */
#define RETRY_MS             1200U
#define STOP_RPM             2.0f
#define STOP_TIMEOUT_MS      600U
#define D2R                  0.0174532925f  /* 度 to 弧度 */

static struct {
    MotionCfg cfg;
    uint8_t inited;
    uint8_t raw_valid;
    float raw_last;

    Pose pose;
    float locked_yaw; /* 置零后的全局目标航向，仅在主动转向验收成功后更新 */

    /* 当前段 */
    MotionPhase phase;
    float tgt_x, tgt_y, tgt_yaw;

    /* 平移段：目标方向 + 里程闭环 */
    float ux_w, uy_w;           /* 目标方向（世界系单位向量） */
    float arc_k;                /* 弧线曲率（有符号 1/mm，κ=扫角/弧长）；0 = 直线 */
    float prog_mm;              /* 沿目标方向已走（里程计实测） */
    float lat_mm;               /* 垂直目标方向的累计偏移 mm；反馈修正 */
    SCurve curve;
    float path_trim, mm_s_per_rpm, filtered_de;
    float x_scale; /* 本段车体 X 轴标定倍率，规划、混控与里程计保持一致 */
    float brake_cross, brake_w, brake_band;
    uint32_t settle_ms;
    float v_now_rpm;            /* 当前速度（加减速斜率限幅后） */
    uint32_t move_ms;           /* 平移段已跑时间（ms） */
    uint32_t total_ms;          /* 整段（含 settle / 重试）已跑 */
    uint32_t settle_left;       /* PH_SETTLE 剩余 ms */
    uint32_t timeout_ms;        /* 本段整段超时上限 ms */
    float pid_err;              /* 本拍航向误差 */
    float pid_last;             /* 上一拍 pid_err，给 D 项算 de */
    float pid_out;              /* 本拍 PID 输出 */
    float pid_i;                /* I 项累加量 */
    float turn_lim;             /* 本段生效的转向限幅 rpm（MoveCmd.rpm 优先） */
    uint8_t retries, translating, quiet_ticks, recovering, longitudinal, strafing;
    uint32_t attempt_ms, stopped_ms;
    float center_x, center_y;
    MoveResult res;
} m;

static volatile uint8_t s_busy; /* tick(ISR) 与主循环共享 */

#define CRIT_ENTER()                \
    uint32_t _pm = __get_PRIMASK(); \
    __disable_irq()
#define CRIT_EXIT() __set_PRIMASK(_pm)

static float wrap180(float a) {
    while (a >= 180.0f)
        a -= 360.0f;
    while (a < -180.0f)
        a += 360.0f;
    return a;
}

/* 取最新一帧 */
static uint8_t imu_sample(void) {
    if (!imu_yaw_is_fresh(IMU_MAX_AGE_MS))
        return 0;
    float acc[3], gyr[3], ang[3];
    imu_scan(acc, gyr, ang);
    const float raw = ang[2];
    if (!m.raw_valid) {
        m.raw_valid = 1;
        m.raw_last  = raw;
        return 1;
    }
    m.pose.yaw_deg += wrap180(raw - m.raw_last);
    m.raw_last = raw;
    return 1;
}

static void consume_odom(void) {
    OdomDelta od;
    if (!odom_take_delta(&od))
        return;
    /* 结算停车期间尚未返回的编码器增量时，沿用本段标定。 */
    if (s_busy && m.translating && (m.phase == PH_MOVE || m.phase == PH_SETTLE))
        od.dx_mm *= m.x_scale;
    const float yr = m.pose.yaw_deg * D2R;
    const float c = cosf(yr), s = sinf(yr);
    const float wx = od.dx_mm * c - od.dy_mm * s;
    const float wy = od.dx_mm * s + od.dy_mm * c;
    if (s_busy && m.phase == PH_MOVE) {
        if (m.arc_k) {
            /* 逐次累加采样间的角度变化，得到实际扫过的角度，支持负角度和多圈圆弧。
             * 径向位移不计入弧线进度。 */
            const float x = m.pose.x_mm - m.center_x;
            const float y = m.pose.y_mm - m.center_y;
            m.prog_mm += atan2f(x * wy - y * wx, x * (x + wx) + y * (y + wy)) / m.arc_k;
        } else {
            m.prog_mm += wx * m.ux_w + wy * m.uy_w;
            m.lat_mm += -wx * m.uy_w + wy * m.ux_w;
        }
    }
    m.pose.x_mm += wx;
    m.pose.y_mm += wy;
}

static void pid_reset(uint8_t wrap) {
    const float e = m.tgt_yaw - m.pose.yaw_deg;
    m.pid_err     = wrap ? wrap180(e) : e;
    m.pid_last    = m.pid_err;
    m.pid_out     = 0.0f;
    m.pid_i       = 0.0f;
    m.filtered_de = 0.0f;
}

/* 航向 PID*/
static void pid_step(float out_limit, uint8_t wrap) {
    const float e     = m.tgt_yaw - m.pose.yaw_deg;
    m.pid_err         = wrap ? wrap180(e) : e;
    const float de    = m.pid_err - m.pid_last;
    const float alpha = TICK_MS / (m.cfg.yaw_d_filter_ms + TICK_MS);
    m.filtered_de += alpha * ((wrap ? wrap180(de) : de) - m.filtered_de);
    const float d = m.filtered_de * m.cfg.yaw_kd;
    m.pid_last    = m.pid_err;
    if (wrap) {
        /* 仅当积分增量不会使输出进一步饱和时才积分。 */
        const float di     = m.pid_err * m.cfg.yaw_ki * ((float)TICK_MS / 1000.0f);
        const float demand = m.pid_err * m.cfg.yaw_kp + d + m.pid_i + di;
        if ((di > 0 && demand <= out_limit) || (di < 0 && demand >= -out_limit))
            m.pid_i += di;
        if (m.pid_i > YAW_I_MAX)
            m.pid_i = YAW_I_MAX;
        else if (m.pid_i < -YAW_I_MAX)
            m.pid_i = -YAW_I_MAX;
    }
    float out = m.pid_err * m.cfg.yaw_kp + d + (wrap ? m.pid_i : 0.0f);
    if (out > out_limit)
        out = out_limit;
    else if (out < -out_limit)
        out = -out_limit;
    m.pid_out = out;
}

static float lat_cmd(void) {
    float v = -m.cfg.lat_kp * m.lat_mm;
    if (v > m.cfg.lat_max_rpm)
        v = m.cfg.lat_max_rpm;
    else if (v < -m.cfg.lat_max_rpm)
        v = -m.cfg.lat_max_rpm;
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
static float brake_cross_correction(float cross, float limit) {
    if (cross * m.brake_cross <= 0)
        m.brake_band = 0.8f;
    else
        m.brake_band = fmaxf(0, m.brake_band - 0.10f);
    const float step = 0.3f * (cross - m.brake_cross);
    m.brake_cross += fmaxf(-1.0f, fminf(1.0f, step));

    /* 不沿旧方向推车，也不让滤波值超过当前需求或制动限幅。 */
    const float filtered = soften_trim(m.brake_cross, m.brake_band);
    if (cross * filtered <= 0)
        return 0;
    return copysignf(fminf(limit, fminf(fabsf(cross), fabsf(filtered))), cross);
}

static void finish_residual(void) {
    m.res.retries      = m.retries;
    m.res.end_phase    = m.phase;
    m.res.odom_age_ms  = odom_age_ms();
    m.res.dx_err_mm    = m.tgt_x - m.pose.x_mm;
    m.res.dy_err_mm    = m.tgt_y - m.pose.y_mm;
    m.res.dyaw_err_deg = wrap180(m.tgt_yaw - m.pose.yaw_deg);
}

/* 已确认停稳且航向合格。沿世界系残差做一次短直线，保留原终点和整段截止时间。 */
static int correct_position(float distance) {
    if (m.arc_k || m.res.correction_mm || distance > m.cfg.position_retry_mm)
        return 0;
    const float speed = fminf(m.curve.peak, m.res.profile == PROFILE_FAST ? 30.0f : 40.0f);
    SCurve correction;
    if (!scurve_plan(&correction, distance, speed, 200, 200, 1000, 1000))
        return 0;
    m.res.correction_mm  = distance;
    m.res.stop_confirmed = 0;
    m.ux_w               = m.res.dx_err_mm / distance;
    m.uy_w               = m.res.dy_err_mm / distance;
    m.curve              = correction;
    m.prog_mm = m.lat_mm = m.path_trim = 0;
    m.move_ms = 0;
    pid_reset(1);
    m.phase = PH_MOVE;
    return 1;
}

static void finish_segment(void) {
    finish_residual();
    const int yaw_bad = fabsf(m.res.dyaw_err_deg) > m.cfg.yaw_tol_deg;
    if (yaw_bad && m.retries < m.cfg.retry_max) {
        m.retries++;
        m.res.retries        = m.retries;
        m.attempt_ms         = 0;
        m.res.stop_confirmed = 0;
        /* 平移时保持与当前航向最接近的等效目标角，跨越 ±180° 时也保持连续。 */
        if (m.translating)
            m.tgt_yaw = m.pose.yaw_deg + m.res.dyaw_err_deg;
        pid_reset(0);
        m.phase = PH_TURN;
        return;
    }
    const float distance = hypotf(m.res.dx_err_mm, m.res.dy_err_mm);
    const float tolerance = m.res.profile == PROFILE_ARC_FAST && m.cfg.arc_fast_tol_mm > 0
                                ? m.cfg.arc_fast_tol_mm : m.cfg.dist_tol_mm;
    if (!yaw_bad && m.translating && distance > tolerance) {
        if (correct_position(distance))
            return;
        m.res.status = MOTION_ERR_POSITION;
    } else {
        m.res.status = yaw_bad ? MOTION_ERR_TIMEOUT : MOTION_OK;
    }
    if (!m.translating && m.res.status == MOTION_OK)
        m.locked_yaw = m.tgt_yaw;
    m.phase = PH_IDLE;
    s_busy  = 0;
}

static void begin_settle(void) {
    car_move(0, 0, 0);
    m.phase       = PH_SETTLE;
    m.settle_left = m.settle_ms;
    m.stopped_ms  = 0;
    m.quiet_ticks = 0;
}

static int wheels_quiet(void) {
    float rpm[4];
    if (!odom_wheel_rpm(rpm))
        return 0;
    for (int i = 0; i < 4; ++i)
        if (fabsf(rpm[i]) > STOP_RPM)
            return 0;
    return 1;
}

static int stop_observed(void) {
    /* CPOS 采样早于速度指令的发送，跳过第一次位置增量。 */
    m.stopped_ms += TICK_MS;
    if (m.stopped_ms < 2U * TICK_MS || !wheels_quiet())
        m.quiet_ticks = 0;
    else if (m.quiet_ticks < 2)
        ++m.quiet_ticks;
    return m.quiet_ticks == 2;
}

static void finish_abort(MotionStatus st) {
    m.recovering = 1;
    m.stopped_ms = m.quiet_ticks = 0;
    finish_residual();
    m.res.status = st;
    m.phase      = PH_IDLE;
    s_busy       = 0;
}

void motion_tick(void) {
    if (!m.inited)
        return;
    if (can_fault()) {
        if (s_busy)
            finish_abort(MOTION_ERR_CAN);
        return;
    }
    if (m.recovering) {
        if (stop_observed()) {
            m.res.stop_confirmed = 1;
            m.recovering         = 0;
        } else {
            car_move(0, 0, 0);
        }
    }
    if (!imu_sample()) {
        if (s_busy) {
            car_move(0, 0, 0);
            finish_abort(MOTION_ERR_IMU);
        }
        return;
    }
    consume_odom();
    if (!s_busy)
        return;

    /* 每拍只选定一批输出指令，到达截止时间时也一样。 */
    const int stale = odom_age_ms() >= ODOM_STALE_MS;
    if (stale || m.total_ms >= m.timeout_ms) {
        car_move(0, 0, 0);
        finish_abort(stale ? MOTION_ERR_ODOM : MOTION_ERR_TIMEOUT);
        return;
    }
    m.total_ms = m.timeout_ms - m.total_ms < TICK_MS ? m.timeout_ms : m.total_ms + TICK_MS;
    switch (m.phase) {
    case PH_MOVE: {
        const float t = m.move_ms * 0.001f;
        if (t >= m.curve.duration_s) {
            m.v_now_rpm = 0;
            begin_settle();
            break;
        }
        /* 将反馈误差对齐到编码器采样时刻。
         * 用该时刻的规划位置与实测位置比较，避免制动时根据过时的位置反复修正。 */
        const CurvePoint sample   = scurve_sample(&m.curve, t + 0.5f * TICK_S);
        const CurvePoint observed = scurve_sample(&m.curve, t - ODOM_DELAY_S - wheel_lag_s());
        const int straight = m.longitudinal && !m.res.correction_mm;
        const int fast = straight && m.res.profile == PROFILE_FAST;
        const int fast_arc = m.res.profile == PROFILE_ARC_FAST;
        const int sprint = straight && m.res.profile == PROFILE_SPRINT;
        if (odom_age_ms() < TICK_MS) {
            const float error  = observed.position - m.prog_mm;
            const float target = (fast ? 6.0f : ALONG_KP) * error;
            m.path_trim += 0.25f * (target - m.path_trim);
        }
        const float brake =
            fmaxf(0, fminf(1, (t - m.curve.brake_start_s) / m.curve.down.duration_s));
        const float fade       = brake * brake * (3 - 2 * brake);
        /* 提速直线段给负载引起的跟踪误差留出修正空间，仍受峰值和制动限速约束。 */
        const float trim_limit = ((fast || fast_arc) ? 0.22f : sprint ? 0.16f : 0.08f) * sample.velocity;
        const float trim       = fmaxf(-trim_limit, fminf(trim_limit, m.path_trim));
        const float speed      = fminf(m.curve.peak, sample.velocity + trim);
        m.v_now_rpm            = speed / m.mm_s_per_rpm;
        if (m.arc_k != 0.0f) {
            const float lead    = sample.position - observed.position;
            const float tangent = m.tgt_yaw * D2R + m.arc_k * (m.prog_mm + lead);
            m.ux_w              = -sinf(tangent);
            m.uy_w              = cosf(tangent);
            const float radius  = hypotf(m.pose.x_mm - m.center_x, m.pose.y_mm - m.center_y);
            m.lat_mm            = 1.0f / m.arc_k - copysignf(radius, m.arc_k);
        }
        const float yaw = m.pose.yaw_deg * D2R;
        const float c = cosf(yaw), s = sinf(yaw);
        const float ux   = c * m.ux_w + s * m.uy_w;
        const float uy   = c * m.uy_w - s * m.ux_w;
        const float gain = m.mm_s_per_rpm / MM_S_PER_RPM;
        /* 制动时，横向和航向修正的限幅比例从当前轮速的 25% 逐步降至 15%。 */
        const float limit = (0.25f - 0.10f * fade) * m.v_now_rpm;
        const int strafe_brake = m.strafing && !m.res.correction_mm && t >= m.curve.brake_start_s;
        const int diagonal = !m.longitudinal && !m.strafing && !m.arc_k && !m.res.correction_mm;
        const int diagonal_brake = diagonal && t >= m.curve.brake_start_s;
        float v_lat = fmaxf(-limit, fminf(limit, lat_cmd()));
        /* 斜行时 X、Y 都含主速度，只在路径法向上平滑纠偏。 */
        if (diagonal_brake)
            v_lat = brake_cross_correction(v_lat, limit);
        pid_step(fminf(limit, m.cfg.yaw_max_rpm), 1);
        /* 仅约束原始前后直线段，提速与快速档标称每拍降约 3 和 3.2 RPM，保留反馈余量。 */
        int max_drop = 0;
        if (straight && t >= m.curve.brake_start_s)
            max_drop = (fast || sprint)
                           ? 5
                           : (int)ceilf(m.curve.down.accel * TICK_S / m.mm_s_per_rpm) + 1;
        /* 普通档每拍标称降约 2 RPM，标定变化跨过取整边界时仍保持 3 RPM 上限。 */
        if (m.res.profile == PROFILE_NORMAL && max_drop > 3)
            max_drop = 3;
        float vx = (ux * m.v_now_rpm - uy * v_lat) * gain / (ODOM_GAIN_X * m.x_scale);
        float vy = (uy * m.v_now_rpm + ux * v_lat) * gain / ODOM_GAIN_Y;
        float w  = m.pid_out * (float)m.cfg.yaw_sign;
        /* 纯横移的垂直修正作用在车体 Y 轴，不能平滑主运动 X 轴。 */
        if (diagonal_brake || strafe_brake || ((fast || sprint) && max_drop)) {
            m.brake_w = filter_trim(w, m.brake_w);
            const float u = fmaxf(0, fminf(1, (75.0f - m.v_now_rpm) / 35.0f));
            const float tail = u * u * (3 - 2 * u);
            if (strafe_brake) {
                vy = brake_cross_correction(vy, limit);
            } else if (fast || sprint) {
                const float band = fast ? 0.85f : 0.75f;
                m.brake_cross = filter_trim(vx, m.brake_cross);
                vx = soften_trim(m.brake_cross, band + (0.85f - band) * tail);
            }
            w = soften_trim(m.brake_w, 0.30f + 0.60f * tail);
        } else {
            m.brake_cross = diagonal ? v_lat : (m.strafing ? vy : vx);
            m.brake_w = w;
        }
        car_move_braking((int)roundf(vx), (int)roundf(vy), (int)roundf(w), max_drop);
        /* 快速直行和快速弧线达到峰值后无法再提速。里程落后超过 10 ms 时，适当放慢
         * 规划进度，每拍最多让出半拍。控制周期和整段超时仍按实际时间计。 */
        uint32_t advance_ms = TICK_MS;
        if ((fast || fast_arc) && speed >= m.curve.peak && odom_age_ms() < TICK_MS) {
            const float lag_ms = (observed.position - m.prog_mm) * 1000 / m.curve.peak;
            advance_ms -= (uint32_t)fminf(TICK_MS / 2, fmaxf(0, lag_ms - 10));
        }
        m.move_ms += advance_ms;
        break;
    }
    case PH_TURN: {
        pid_step(m.turn_lim, 0);
        int w = (int)(m.pid_out * (float)m.cfg.yaw_sign);
        if (fabsf(m.pid_err) > m.cfg.yaw_tol_deg && w > -(int)TURN_MIN_RPM && w < (int)TURN_MIN_RPM)
            w = (m.pid_err > 0.0f ? (int)TURN_MIN_RPM : -(int)TURN_MIN_RPM) * (int)m.cfg.yaw_sign;
        if (fabsf(m.pid_err) <= m.cfg.yaw_tol_deg || (m.retries && m.attempt_ms >= RETRY_MS)) {
            begin_settle();
        } else {
            m.attempt_ms += TICK_MS;
            car_move(0, 0, w);
        }
        break;
    }
    case PH_SETTLE:
        m.settle_left = m.settle_left > TICK_MS ? m.settle_left - TICK_MS : 0;
        if (stop_observed() && !m.settle_left) {
            m.res.stop_confirmed = 1;
            finish_segment();
        } else {
            car_move(0, 0, 0);
            if (m.stopped_ms >= m.settle_ms + STOP_TIMEOUT_MS)
                finish_abort(MOTION_ERR_STOP);
        }
        break;
    default: break;
    }
}

void motion_init(const MotionCfg* cfg) {
    if (s_busy || m.recovering)
        return;
    m.inited = 0;
    s_busy   = 0;
    if (cfg == 0)
        return;
    if (!isfinite(cfg->accel_mm_s2) || cfg->accel_mm_s2 <= 0 || !isfinite(cfg->decel_mm_s2)
        || cfg->decel_mm_s2 <= 0 || !isfinite(cfg->accel_jerk_mm_s3) || cfg->accel_jerk_mm_s3 <= 0
        || !isfinite(cfg->decel_jerk_mm_s3) || cfg->decel_jerk_mm_s3 <= 0
        || !isfinite(cfg->yaw_d_filter_ms) || cfg->yaw_d_filter_ms < 0 || !isfinite(cfg->yaw_kp)
        || !isfinite(cfg->yaw_ki) || !isfinite(cfg->yaw_kd) || !isfinite(cfg->lat_kp)
        || !isfinite(cfg->lat_max_rpm) || !isfinite(cfg->yaw_max_rpm)
        || !isfinite(cfg->turn_max_rpm) || !isfinite(cfg->dist_tol_mm)
        || !isfinite(cfg->yaw_tol_deg) || cfg->yaw_ki < 0 || cfg->yaw_kd < 0 || cfg->lat_kp < 0
        || cfg->yaw_max_rpm < 0 || cfg->turn_max_rpm > cfg->wheel_max_rpm || cfg->acc == 0
        || cfg->wheel_max_rpm == 0 || cfg->wheel_max_rpm > 5000 || cfg->default_rpm == 0
        || cfg->default_rpm > cfg->wheel_max_rpm || cfg->yaw_kp <= 0.0f || cfg->turn_max_rpm <= 0.0f
        || cfg->yaw_tol_deg <= 0.0f || cfg->dist_tol_mm <= 0.0f || cfg->lat_max_rpm < 0.0f
        || (cfg->yaw_sign != 1 && cfg->yaw_sign != -1) || cfg->retry_max > 3
        || !isfinite(cfg->arc_fast_tol_mm) || cfg->arc_fast_tol_mm < 0
        || cfg->position_retry_mm > 15) {
        return;
    }
    m.cfg = *cfg;
    set_accel(cfg->acc);
    set_wheel_limit(cfg->wheel_max_rpm);
    odom_set_limit(cfg->wheel_max_rpm);

    m.pose.x_mm    = 0.0f;
    m.pose.y_mm    = 0.0f;
    m.pose.yaw_deg = 0.0f;
    m.locked_yaw   = 0.0f;
    m.raw_valid    = 0;
    m.raw_last     = 0.0f;
    m.phase        = PH_IDLE;
    m.retries      = 0;
    m.res          = (MoveResult){.status = MOTION_OK};
    m.inited       = 1;
}

typedef struct {
    uint16_t rpm, settle_ms;
    float accel, decel, up_jerk, down_jerk;
} PathLimits;

static PathLimits path_limits(MotionProfile profile) {
    switch (profile) {
    case PROFILE_PRECISION: return (PathLimits){100, 200, 600, 500, 2500, 2000};
    case PROFILE_ARC_FAST: return (PathLimits){200, 100, 2000, 1000, 10000, 4000};
    case PROFILE_NORMAL: return (PathLimits){180, 150, 1000, 540, 5000, 1600};
    case PROFILE_SPRINT: return (PathLimits){250, 150, 2100, 815, 12000, 2300};
    case PROFILE_FAST: return (PathLimits){300, 150, 2100, 880, 12000, 2500};
    default:
        return (PathLimits){m.cfg.default_rpm, m.cfg.settle_ms,        m.cfg.accel_mm_s2,
                            m.cfg.decel_mm_s2, m.cfg.accel_jerk_mm_s3, m.cfg.decel_jerk_mm_s3};
    }
}

/* 根据指令指定的路径几何参数一次性选定速度模式。
 * 制动过程中保持加速度和加加速度上限不变。 */
static MotionProfile select_profile(const MoveCmd* cmd, float length) {
    if (cmd->profile != PROFILE_AUTO)
        return cmd->profile;
    if (length <= m.cfg.auto_precision_mm
        || (cmd->arc_deg && cmd->arc_r_mm <= m.cfg.auto_radius_mm))
        return PROFILE_PRECISION;
    if (cmd->arc_deg)
        return PROFILE_ARC_FAST;
    if (!cmd->dx_mm) {
        if (m.cfg.auto_fast_mm && length >= m.cfg.auto_fast_mm)
            return PROFILE_FAST;
        if (m.cfg.auto_sprint_mm && length >= m.cfg.auto_sprint_mm)
            return PROFILE_SPRINT;
    }
    return PROFILE_NORMAL;
}

MotionStatus motion_exec(const MoveCmd* cmd) {
    if (!m.inited)
        return MOTION_ERR_NOT_INIT;
    if (cmd == 0 || (unsigned)cmd->profile > PROFILE_ARC_FAST
        || (cmd->profile == PROFILE_ARC_FAST && !cmd->arc_deg)
        || !isfinite(cmd->dx_mm)
        || !isfinite(cmd->dy_mm) || !isfinite(cmd->arc_deg) || !isfinite(cmd->arc_r_mm)
        || !isfinite(cmd->dyaw_deg))
        return MOTION_ERR_RANGE;

    if (s_busy)
        return MOTION_ERR_BUSY;

    const int point = cmd->mode == MOVE_TO_XY;
    const int face  = cmd->mode == MOVE_TO_YAW;
    if ((unsigned)cmd->mode > MOVE_TO_YAW
        || (cmd->mode != MOVE_RELATIVE
            && (cmd->dx_mm || cmd->dy_mm || cmd->dyaw_deg || cmd->arc_deg || cmd->arc_r_mm
                || cmd->rpm > m.cfg.wheel_max_rpm))
        || (face && !isfinite(cmd->target.yaw_deg)))
        return MOTION_ERR_RANGE;

    /* 按锁定航向逆旋转，仅用于选速、轮速约束和规划。验收始终使用原世界坐标。 */
    MoveCmd local;
    float world_dist = 0;
    if (point) {
        const Pose start = motion_pose();
        const float x = cmd->target.x_mm - start.x_mm;
        const float y = cmd->target.y_mm - start.y_mm;
        world_dist = hypotf(x, y);
        const float a = remainderf(m.locked_yaw, 360.0f) * D2R;
        const float c = cosf(a), s = sinf(a);
        local = *cmd;
        local.dx_mm = x * c + y * s;
        local.dy_mm = y * c - x * s;
        /* 消除直角旋转的浮点尾差，保留纯前后/横移的选速规则。 */
        if (world_dist >= 1 && fabsf(local.dx_mm) < 0.001f)
            local.dx_mm = 0;
        if (world_dist >= 1 && fabsf(local.dy_mm) < 0.001f)
            local.dy_mm = 0;
        cmd = &local;
    }

    /* 在主循环中保持中断开启，完成运动规划。只有读取位姿快照和
     * 提交已通过检查的运动段时需要保证原子性。 */
    const float dist  = hypotf(cmd->dx_mm, cmd->dy_mm);
    float adyaw       = fabsf(cmd->dyaw_deg);
    const int is_arc  = cmd->arc_deg != 0;
    const int transl  = point ? world_dist > m.cfg.dist_tol_mm : (dist >= 0.5f || is_arc);
    const float sweep = cmd->arc_deg * D2R;
    const float arc_L = is_arc ? cmd->arc_r_mm * fabsf(sweep) : 0;
    if (!isfinite(world_dist) || !isfinite(dist) || adyaw > 1000000.0f || (transl && adyaw != 0)
        || (is_arc
            && (cmd->dx_mm || cmd->dy_mm || !isfinite(arc_L) || arc_L < 0.5f
                || !isfinite(1.0f / cmd->arc_r_mm))))
        return MOTION_ERR_RANGE;
    const MotionProfile profile =
        transl ? select_profile(cmd, is_arc ? arc_L : dist) : PROFILE_DEFAULT;
    const PathLimits limits = path_limits(profile);
    const float ux          = is_arc || !transl ? 0 : cmd->dx_mm / dist;
    const float uy          = is_arc || !transl ? 1 : cmd->dy_mm / dist;
    SCurve curve            = {0};
    float mm_s_per_rpm      = 0;
    /* 两轴位移比小于试车路线的 1:5 时，线性过渡到纯轴标定。
     * 避免上段微小残差让近似横移的长距离航点突然切换整段增益。 */
    const float ax = fabsf(cmd->dx_mm), ay = fabsf(cmd->dy_mm);
    const float blend = transl && !is_arc ? fminf(1, 5 * fminf(ax, ay) / fmaxf(ax, ay)) : 0;
    const float x_scale = 1 + blend * (ODOM_DIAGONAL_X_SCALE - 1);
    const float gain_x = ODOM_GAIN_X * x_scale;
    if (transl) {
        if (cmd->rpm > m.cfg.wheel_max_rpm)
            return MOTION_ERR_RANGE;
        const float rpm  = cmd->rpm ? cmd->rpm : fminf(limits.rpm, m.cfg.wheel_max_rpm);
        const float gain = is_arc ? ODOM_GAIN_Y : gain_x * ux * ux + ODOM_GAIN_Y * uy * uy;
        mm_s_per_rpm     = MM_S_PER_RPM * gain;
        /* 按理论轮速分配中转速最高的车轮预留速度余量。 */
        const float mix = is_arc ? hypotf(1 / ODOM_GAIN_X, 1 / ODOM_GAIN_Y)
                                 : fabsf(ux) / gain_x + fabsf(uy) / ODOM_GAIN_Y;
        float speed     = fminf(rpm * mm_s_per_rpm, m.cfg.wheel_max_rpm * MM_S_PER_RPM / mix);
        if (is_arc)
            speed = fminf(speed, sqrtf(limits.accel * cmd->arc_r_mm));
        const uint32_t ramp = cmd->ramp_ms ? cmd->ramp_ms : m.cfg.ramp_ms;
        const float accel   = ramp ? fminf(limits.accel, speed * 1000 / ramp) : limits.accel;
        if (!scurve_plan(
                &curve, is_arc ? arc_L : dist, speed, accel, limits.decel, limits.up_jerk,
                limits.down_jerk))
            return MOTION_ERR_RANGE;
    }

    MotionStatus st = MOTION_OK;
    CRIT_ENTER();
    do {
        if (s_busy) {
            st = MOTION_ERR_BUSY;
            break;
        }
        if (can_fault()) {
            st = MOTION_ERR_CAN;
            break;
        }
        if (m.recovering) {
            st = MOTION_ERR_STOP;
            break;
        }
        if (!imu_sample()) {
            st = MOTION_ERR_IMU;
            break;
        }

        if ((point || face || transl || adyaw >= m.cfg.yaw_tol_deg)
            && (!odom_ready() || odom_age_ms() >= ODOM_STALE_MS)) {
            st = MOTION_ERR_ODOM;
            break;
        }
        if (point && !transl) {
            const float ex = cmd->target.x_mm - m.pose.x_mm;
            const float ey = cmd->target.y_mm - m.pose.y_mm;
            if (hypotf(ex, ey) > m.cfg.dist_tol_mm) {
                st = MOTION_ERR_POSITION;
                break;
            }
            m.res = (MoveResult){.status = MOTION_OK, .dx_err_mm = ex, .dy_err_mm = ey};
            break;
        }
        /* 绝对航向按最新 IMU 走最短转角，零度也是有效目标。 */
        const float turn = face ? wrap180(fmodf(cmd->target.yaw_deg, 360.0f)
                                          - fmodf(m.pose.yaw_deg, 360.0f))
                                : cmd->dyaw_deg;
        adyaw = fabsf(turn);
        if (!transl && adyaw < m.cfg.yaw_tol_deg) {
            if (face)
                m.locked_yaw = m.pose.yaw_deg + turn;
            m.res = (MoveResult){.status = MOTION_OK};
            break;
        }

        /* 先选离实测航向最近的等效锁定角，再叠加完整转角，保留多圈指令。
         * 路径几何也沿锁定方向展开，里程计和车轮混控仍使用实测航向。 */
        const float base = m.locked_yaw + 360.0f * roundf((m.pose.yaw_deg - m.locked_yaw) / 360.0f);
        m.tgt_yaw      = (face ? m.pose.yaw_deg : base) + turn;
        const float yr = base * D2R;
        const float c = cosf(yr), s = sinf(yr);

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
        m.tgt_x = point ? cmd->target.x_mm : m.pose.x_mm + step_x * c - step_y * s;
        m.tgt_y = point ? cmd->target.y_mm : m.pose.y_mm + step_x * s + step_y * c;

        m.retries                   = 0;
        m.total_ms                  = 0;
        m.move_ms                   = 0;
        m.translating               = transl;
        m.x_scale                   = x_scale;
        m.longitudinal              = transl && !is_arc && !cmd->dx_mm;
        m.strafing                  = transl && !is_arc && !cmd->dy_mm;
        m.attempt_ms                = 0;
        m.settle_ms                 = transl ? limits.settle_ms : m.cfg.settle_ms;
        const uint32_t retry_budget = m.cfg.retry_max * (RETRY_MS + m.settle_ms + STOP_TIMEOUT_MS);
        if (transl) {
            if (is_arc) {
                m.center_x = m.pose.x_mm - c / arc_k;
                m.center_y = m.pose.y_mm - s / arc_k;
            }
            m.arc_k               = is_arc ? arc_k : 0.0f;
            m.ux_w                = ux * c - uy * s;
            m.uy_w                = ux * s + uy * c;
            m.turn_lim            = m.cfg.turn_max_rpm;
            m.prog_mm             = 0.0f;
            m.lat_mm              = 0.0f;
            m.v_now_rpm           = 0.0f;
            m.path_trim           = 0;
            m.brake_cross = m.brake_w = 0;
            m.brake_band = 0.8f;
            m.curve               = curve;
            m.mm_s_per_rpm        = mm_s_per_rpm;
            const uint32_t dur_ms = (uint32_t)ceilf(m.curve.duration_s * 1000);
            m.timeout_ms =
                cmd->timeout_ms ? cmd->timeout_ms : dur_ms + m.settle_ms + retry_budget + 2000U;
            m.settle_left = 0;
            m.phase       = PH_MOVE;
        } else {
            if (cmd->rpm > m.cfg.wheel_max_rpm) {
                st = MOTION_ERR_RANGE;
                break;
            }
            m.arc_k       = 0.0f;
            m.turn_lim    = cmd->rpm ? (float)cmd->rpm : m.cfg.turn_max_rpm;
            m.settle_left = 0;
            m.timeout_ms  = cmd->timeout_ms ? cmd->timeout_ms
                                            : MIN_TURN_TIMEOUT + retry_budget + m.settle_ms
                                                 + (uint32_t)(adyaw * (float)TURN_TIMEOUT_PER_DEG);
            m.phase       = PH_TURN;
        }
        m.res = (MoveResult){.status = MOTION_RUNNING, .profile = profile};
        pid_reset(transl ? 1 : 0);
        s_busy = 1;
    } while (0);
    CRIT_EXIT();
    return st;
}

uint8_t motion_is_busy(void) { return s_busy; }

void motion_abort(void) {
    CRIT_ENTER();
    if (s_busy) {
        can_cancel_pending();
        car_move(0, 0, 0);
        finish_abort(can_fault() ? MOTION_ERR_CAN : MOTION_ERR_TIMEOUT);
    }
    CRIT_EXIT();
}

void motion_reset_pose(void) {
    CRIT_ENTER();
    if (s_busy) {
        CRIT_EXIT();
        return;
    }
    m.pose.x_mm    = 0.0f;
    m.pose.y_mm    = 0.0f;
    m.pose.yaw_deg = 0.0f;
    m.locked_yaw   = 0.0f;
    m.raw_valid    = 0;
    CRIT_EXIT();
}

MoveResult motion_wait(uint32_t timeout_ms) {
    const uint32_t t0 = HAL_GetTick();
    while (s_busy) {
        if (can_fault() || (timeout_ms && (uint32_t)(HAL_GetTick() - t0) > timeout_ms)) {
            motion_abort();
            break;
        }
        HAL_Delay(1);
    }
    return motion_result();
}

float motion_dist_tol_mm(void) { return m.cfg.dist_tol_mm; }

Pose motion_pose(void) {
    CRIT_ENTER();
    Pose p = m.pose;
    CRIT_EXIT();
    return p;
}

MoveResult motion_result(void) {
    CRIT_ENTER();
    MoveResult r = m.res;
    CRIT_EXIT();
    return r;
}
