#include "motion.h"
#include "can_zdt.h"
#include "controller.h"
#include "planner.h"
#include "nailong_move.h"
#include "odom.h"
#include "scurve.h"
#include "stm32f4xx_hal.h"
#include <math.h>

#define MIN_TURN_TIMEOUT     3000U /* 转向段超时基数 ms */
#define TURN_TIMEOUT_PER_DEG 40U   /* 转向每度追加的超时 ms */
#define STOP_RPM             2.0f

static MotionState m;
static volatile uint8_t s_busy;    /* tick(ISR) 与主循环共享 */

#define CRIT_ENTER()                \
    uint32_t _pm = __get_PRIMASK(); \
    __disable_irq()
#define CRIT_EXIT() __set_PRIMASK(_pm)

static void consume_odom(void) {
    OdomDelta od;
    if (!odom_take_delta(&od))
        return;
    /* 结算停车期间尚未返回的编码器增量时，沿用本段标定。 */
    const int calibrated  = s_busy && m.translating && (m.phase == PH_MOVE || m.phase == PH_SETTLE);
    const Pose previous   = m.pose;
    const OdomDelta world = pose_integrate(&m.pose, od, calibrated ? m.x_scale : 1.0f);
    if (s_busy && m.phase == PH_MOVE)
        controller_track(&m, world, previous);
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
    m.move_ms                          = 0;
    pid_reset(&m, 1);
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
        pid_reset(&m, 0);
        m.phase = PH_TURN;
        return;
    }
    const float distance  = hypotf(m.res.dx_err_mm, m.res.dy_err_mm);
    const float tolerance = m.res.profile == PROFILE_ARC_FAST && m.cfg.arc_fast_tol_mm > 0
                              ? m.cfg.arc_fast_tol_mm
                              : m.cfg.dist_tol_mm;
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
    if (!pose_update_yaw(&m.pose, &m.yaw)) {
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
#if ENABLE_TELEOP
    m.planned_mm_s = m.controlled_mm_s = 0;
#endif
    switch (m.phase) {
    case PH_MOVE: {
        if (m.move_ms * 0.001f >= m.curve.duration_s) {
            m.v_now_rpm = 0;
            begin_settle();
        } else {
            controller_move(&m);
        }
        break;
    }
    case PH_TURN: {
        const int w = controller_turn(&m);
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
        || cfg->wheel_max_rpm == 0 || cfg->wheel_max_rpm > MOTOR_RPM_LIMIT || cfg->default_rpm == 0
        || cfg->default_rpm > cfg->wheel_max_rpm || cfg->yaw_kp <= 0.0f || cfg->turn_max_rpm <= 0.0f
        || cfg->yaw_tol_deg <= 0.0f || cfg->dist_tol_mm <= 0.0f || cfg->lat_max_rpm < 0.0f
        || (cfg->yaw_sign != 1 && cfg->yaw_sign != -1) || cfg->retry_max > 3
        || !isfinite(cfg->arc_fast_tol_mm) || cfg->arc_fast_tol_mm < 0
        || cfg->position_retry_mm > MAX_POSITION_RETRY_MM) {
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
    m.yaw          = (YawTracker){0};
    m.phase        = PH_IDLE;
    m.retries      = 0;
    m.res          = (MoveResult){.status = MOTION_OK};
    m.inited       = 1;
}

MotionStatus motion_validate(const MoveCmd* cmd) {
    if (!m.inited)
        return MOTION_ERR_NOT_INIT;
    return planner_validate(&m.cfg, cmd);
}

MotionStatus motion_exec(const MoveCmd* cmd) {
    MotionStatus st = motion_validate(cmd);
    if (st != MOTION_OK)
        return st;
    if (s_busy)
        return MOTION_ERR_BUSY;

    /* 在主循环中保持中断开启，完成运动规划。只有读取位姿快照和
     * 提交已通过检查的运动段时需要保证原子性。 */
    MotionPlan plan;
    st = planner_build(&plan, &m.cfg, cmd, motion_pose(), m.locked_yaw);
    if (st != MOTION_OK)
        return st;

    const int point  = cmd->mode == MOVE_TO_XY;
    const int face   = cmd->mode == MOVE_TO_YAW;
    const int transl = plan.translating;
    float adyaw      = fabsf(cmd->dyaw_deg);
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
        if (!pose_update_yaw(&m.pose, &m.yaw)) {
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
        const float turn =
            face ? wrap180(fmodf(cmd->target.yaw_deg, 360.0f) - fmodf(m.pose.yaw_deg, 360.0f))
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
        m.tgt_yaw        = (face ? m.pose.yaw_deg : base) + turn;
        m.tgt_x          = point ? cmd->target.x_mm : m.pose.x_mm + plan.step_x;
        m.tgt_y          = point ? cmd->target.y_mm : m.pose.y_mm + plan.step_y;

        m.retries      = 0;
        m.total_ms     = 0;
        m.move_ms      = 0;
        m.translating  = transl;
        m.x_scale      = plan.x_scale;
        m.longitudinal = plan.longitudinal;
        m.strafing     = plan.strafing;
        m.attempt_ms   = 0;
        m.settle_ms    = plan.settle_ms;
        m.settle_left  = 0;
        m.arc_k        = plan.arc_k;
        if (transl) {
            m.center_x    = m.pose.x_mm + plan.center_dx;
            m.center_y    = m.pose.y_mm + plan.center_dy;
            m.ux_w        = plan.ux_w;
            m.uy_w        = plan.uy_w;
            m.turn_lim    = m.cfg.turn_max_rpm;
            m.prog_mm     = 0.0f;
            m.lat_mm      = 0.0f;
            m.v_now_rpm   = 0.0f;
            m.path_trim   = 0;
            m.brake_cross = m.brake_w = 0;
            m.brake_band              = 0.8f;
            m.curve                   = plan.curve;
            m.mm_s_per_rpm            = plan.mm_s_per_rpm;
            m.timeout_ms              = plan.timeout_ms;
            m.phase                   = PH_MOVE;
        } else {
            m.turn_lim   = cmd->rpm ? (float)cmd->rpm : m.cfg.turn_max_rpm;
            m.timeout_ms = cmd->timeout_ms ? cmd->timeout_ms
                                           : MIN_TURN_TIMEOUT + plan.timeout_ms
                                                 + (uint32_t)(adyaw * (float)TURN_TIMEOUT_PER_DEG);
            m.phase      = PH_TURN;
        }
        m.res = (MoveResult){.status = MOTION_RUNNING, .profile = plan.profile};
        pid_reset(&m, transl ? 1 : 0);
        s_busy = 1;
    } while (0);
    CRIT_EXIT();
    return st;
}

uint8_t motion_is_busy(void) { return s_busy; }

#if ENABLE_TELEOP
// 手动转向后以实测车头为下一段的基准，保留世界坐标和连续航向。
void motion_lock_current_yaw(void) {
    CRIT_ENTER();
    if (!s_busy && !m.recovering)
        m.locked_yaw = m.pose.yaw_deg;
    CRIT_EXIT();
}

uint8_t motion_recovering(void) { return m.recovering; }

// 两个速度各占 16 位，单位为 0.1 mm/s。
uint32_t motion_speed_sample(void) {
    if (!s_busy || m.phase != PH_MOVE)
        return 0;
    return ((uint32_t)roundf(m.planned_mm_s * 10) << 16) |
           (uint32_t)roundf(m.controlled_mm_s * 10);
}
#endif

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
    m.yaw          = (YawTracker){0};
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
