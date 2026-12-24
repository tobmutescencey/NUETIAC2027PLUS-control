#include "motion.h"
#include "imu.h"
#include "nailong_move.h"
#include "odom.h"
#include "stm32f4xx_hal.h"
#include <math.h>

#define TICK_MS              20U           /* 控制拍 ms；motion_tick 每拍一次 */
#define TURN_MIN_RPM         1.0f          /* 原地转向未到位时的最小轮速 */
#define IMU_MAX_AGE_MS       250U          /* 若IMU yaw帧超过250ms没更新，报MOTION_ERR_IMU */
#define ODOM_STALE_MS        300U          /* 若里程计超过300ms没结算，报MOTION_ERR_ODOM */
#define MM_S_PER_RPM         5.08f         /* 1rpm 对应轮缘线速 mm/s */
#define YAW_I_MAX            20.0f         /* I项输出限幅 rpm（防积分 windup） */
#define ODOM_LAG_TICKS       1.0f          /* odom 增量滞后拍数 */
#define BRAKE_DECEL_MM_S2    1250.0f       /* 刹车最大加速度 mm/s² */
#define MIN_MOVE_MS          100U          /* 平移段时长下限 ms */
#define MIN_TURN_TIMEOUT     3000U         /* 转向段超时基数 ms */
#define TURN_TIMEOUT_PER_DEG 40U           /* 转向每度追加的超时 ms */
#define RETRY_MARGIN_MS      3000U         /* 平移段超时里预留的重试余量ms */
#define D2R                  0.0174532925f /* 度 to 弧度 */

enum { PH_IDLE = 0, PH_MOVE, PH_TURN, PH_SETTLE };

static struct {
    MotionCfg cfg;
    uint8_t inited;
    uint8_t raw_valid;
    float raw_last;

    Pose pose;

    /* 当前段 */
    uint8_t phase;
    float tgt_x, tgt_y, tgt_yaw;

    /* 平移段：目标方向 + 里程闭环 */
    float ux_b, uy_b;           /* 目标方向（车体系单位向量；弧线每拍随 prog 转） */
    float ux_w, uy_w;           /* 目标方向（世界系单位向量） */
    float arc_k;                /* 弧线曲率（有符号 1/mm，κ=扫角/弧长）；0 = 直线 */
    float tgt_dist_mm;          /* 本段要走的总距离 */
    float prog_mm;              /* 沿目标方向已走（里程计实测） */
    float lat_mm;               /* 垂直目标方向的累计偏移 mm；反馈修正 */
    float v_cmd_rpm;            /* 巡航速度上限（沿目标方向） */
    float v_now_rpm;            /* 当前速度（加减速斜率限幅后） */
    uint32_t move_ms;           /* 平移段已跑（给起步 S 曲线用） */
    uint32_t total_ms;          /* 整段（含 settle / 重试）已跑 */
    uint32_t settle_left;       /* PH_SETTLE 剩余 ms */
    uint32_t timeout_ms;        /* 本段整段超时上限 ms */
    float pid_err;              /* 本拍航向误差 */
    float pid_last;             /* 上一拍 pid_err，给 D 项算 de */
    float pid_out;              /* 本拍 PID 输出 */
    float pid_i;                /* I 项累加量 */
    uint32_t ramp_ms;           /* 本段生效的斜坡 ms（MoveCmd.ramp_ms 优先） */
    float turn_lim;             /* 本段生效的转向限幅 rpm（MoveCmd.rpm 优先） */
    uint32_t launch_ms;         /* 本段起步慢走时长 */
    float launch_rpm;           /* 本段起步慢走上限 rpm */
    uint8_t retries;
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
    const float yr = m.pose.yaw_deg * D2R;
    const float c = cosf(yr), s = sinf(yr);
    const float wx = od.dx_mm * c - od.dy_mm * s;
    const float wy = od.dx_mm * s + od.dy_mm * c;
    m.pose.x_mm += wx;
    m.pose.y_mm += wy;
    if (s_busy && (m.phase == PH_MOVE || m.phase == PH_SETTLE)) {
        m.prog_mm += wx * m.ux_w + wy * m.uy_w;
        m.lat_mm += -wx * m.uy_w + wy * m.ux_w;
    }
}

static void pid_reset(uint8_t wrap) {
    const float e = m.tgt_yaw - m.pose.yaw_deg;
    m.pid_err     = wrap ? wrap180(e) : e;
    m.pid_last    = m.pid_err;
    m.pid_out     = 0.0f;
    m.pid_i       = 0.0f;
}

/* 航向 PID*/
static void pid_step(float out_limit, uint8_t wrap) {
    const float e  = m.tgt_yaw - m.pose.yaw_deg;
    m.pid_err      = wrap ? wrap180(e) : e;
    const float de = m.pid_err - m.pid_last;
    const float d  = (wrap ? wrap180(de) : de) * m.cfg.yaw_kd;
    m.pid_last     = m.pid_err;
    if (wrap) {
        m.pid_i += m.pid_err * m.cfg.yaw_ki * ((float)TICK_MS / 1000.0f);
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

static void finish_residual(void) {
    m.res.dx_err_mm    = m.tgt_x - m.pose.x_mm;
    m.res.dy_err_mm    = m.tgt_y - m.pose.y_mm;
    m.res.dyaw_err_deg = wrap180(m.tgt_yaw - m.pose.yaw_deg);
}

static void finish_segment(void) {
    finish_residual();
    const int yaw_bad = fabsf(m.res.dyaw_err_deg) > m.cfg.yaw_tol_deg;
    if (yaw_bad && m.retries < m.cfg.retry_max) {
        m.retries++;
        pid_reset(0);
        m.phase = PH_TURN;
        return;
    }
    m.res.status = yaw_bad ? MOTION_ERR_TIMEOUT : MOTION_OK;
    m.phase      = PH_IDLE;
    s_busy       = 0;
}

static void finish_abort(MotionStatus st) {
    finish_residual();
    m.res.status = st;
    m.phase      = PH_IDLE;
    s_busy       = 0;
}

void motion_tick(void) {
    if (!m.inited)
        return;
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

    switch (m.phase) {
    case PH_MOVE: {
        if (odom_age_ms() > ODOM_STALE_MS) {
            car_move(0, 0, 0);
            finish_abort(MOTION_ERR_ODOM);
            break;
        }
        /* 弧线：前进方向随已走弧长转 ψ=κ·prog（κ 有符号，+左弯），车头不动。
         * dir_b = (−sinψ, cosψ)：ψ=0 朝车头，ψ=+90° 朝左。 */
        if (m.arc_k != 0.0f) {
            const float psi = m.arc_k * m.prog_mm;
            m.ux_b          = -sinf(psi);
            m.uy_b          = cosf(psi);
            const float cy  = m.tgt_yaw * D2R;
            const float cc = cosf(cy), ss = sinf(cy);
            m.ux_w = m.ux_b * cc - m.uy_b * ss;
            m.uy_w = m.ux_b * ss + m.uy_b * cc;
        }
        const float mm_tick   = MM_S_PER_RPM * ((float)TICK_MS / 1000.0f);
        const float lead_mm   = m.v_now_rpm * mm_tick * ODOM_LAG_TICKS;
        const float remaining = m.tgt_dist_mm - m.prog_mm - lead_mm;
        const float dv        = (m.ramp_ms > 0) ? (m.v_cmd_rpm * (float)TICK_MS / (float)m.ramp_ms)
                                                : m.v_cmd_rpm; /* 每拍加速上限 rpm */
        const float dv_dec    = BRAKE_DECEL_MM_S2 / MM_S_PER_RPM * ((float)TICK_MS / 1000.0f);
        float v_des           = 0.0f;
        const float rem_brake = remaining - m.cfg.dist_tol_mm;
        if (rem_brake > 0.0f) {
            v_des = sqrtf(2.0f * dv_dec * rem_brake / mm_tick);
            if (v_des > m.v_cmd_rpm)
                v_des = m.v_cmd_rpm;
        }
        if (m.launch_ms > 0) {
            if (m.move_ms < m.launch_ms) {
                const float u   = ((float)m.move_ms + 0.5f * (float)TICK_MS) / (float)m.launch_ms;
                const float cap = m.launch_rpm * u * u * (3.0f - 2.0f * u);
                if (v_des > cap)
                    v_des = cap;
            }
        } else if (m.ramp_ms > 0 && m.move_ms < m.ramp_ms) {
            const float u   = ((float)m.move_ms + 0.5f * (float)TICK_MS) / (float)m.ramp_ms;
            const float cap = m.v_cmd_rpm * u * u * (3.0f - 2.0f * u);
            if (v_des > cap)
                v_des = cap;
        }
        float step = v_des - m.v_now_rpm;
        if (step > dv)
            step = dv;
        else if (step < -dv_dec)
            step = -dv_dec;
        m.v_now_rpm += step;
        if (m.v_now_rpm < 0.0f)
            m.v_now_rpm = 0.0f;

        /* 横向修正：lat_mm = 里程计实测的垂直目标方向（弧线=垂直切线）累计偏移，
         * lat_cmd 给 -lat_kp*lat_mm (rpm)，沿车体系垂直方向 n_b=(-uy_b, ux_b) 修回。
         */
        const float v_lat = lat_cmd();

        pid_step(m.cfg.yaw_max_rpm, 1);
        car_move(
            (int)(m.ux_b * m.v_now_rpm - m.uy_b * v_lat),
            (int)(m.uy_b * m.v_now_rpm + m.ux_b * v_lat), (int)(m.pid_out * (float)m.cfg.yaw_sign));
        m.move_ms += TICK_MS;

        if (remaining <= m.cfg.dist_tol_mm) {
            car_move(0, 0, 0);
            if (m.cfg.settle_ms) {
                m.settle_left = m.cfg.settle_ms;
                pid_reset(1);
                m.phase = PH_SETTLE;
            } else {
                finish_segment();
            }
        }
        break;
    }
    case PH_TURN: {
        pid_step(m.turn_lim, 0);
        int w = (int)(m.pid_out * (float)m.cfg.yaw_sign);
        if (fabsf(m.pid_err) > m.cfg.yaw_tol_deg && w > -(int)TURN_MIN_RPM && w < (int)TURN_MIN_RPM)
            w = (m.pid_err > 0.0f ? (int)TURN_MIN_RPM : -(int)TURN_MIN_RPM) * (int)m.cfg.yaw_sign;
        car_move(0, 0, w);
        if (fabsf(m.tgt_yaw - m.pose.yaw_deg) <= m.cfg.yaw_tol_deg) {
            car_move(0, 0, 0);
            finish_segment();
        }
        break;
    }
    case PH_SETTLE: {
        const float v_lat = lat_cmd();
        pid_step(m.cfg.yaw_max_rpm, 1);
        car_move(
            (int)(-m.uy_b * v_lat), (int)(m.ux_b * v_lat),
            (int)(m.pid_out * (float)m.cfg.yaw_sign));
        if (m.settle_left <= TICK_MS) {
            car_move(0, 0, 0);
            m.settle_left = 0;
            finish_segment();
        } else {
            m.settle_left -= TICK_MS;
        }
        break;
    }
    default: break;
    }

    if (s_busy) {
        m.total_ms += TICK_MS;
        if (m.total_ms > m.timeout_ms) {
            car_move(0, 0, 0);
            finish_abort(MOTION_ERR_TIMEOUT);
        }
    }
}

void motion_init(const MotionCfg* cfg) {
    m.inited = 0;
    s_busy   = 0;
    if (cfg == 0)
        return;
    if (cfg->acc == 0 || cfg->wheel_max_rpm == 0 || cfg->default_rpm == 0
        || cfg->default_rpm > cfg->wheel_max_rpm || cfg->yaw_kp <= 0.0f || cfg->turn_max_rpm <= 0.0f
        || cfg->yaw_tol_deg <= 0.0f || cfg->dist_tol_mm <= 0.0f || cfg->lat_max_rpm < 0.0f
        || (cfg->yaw_sign != 1 && cfg->yaw_sign != -1) || cfg->retry_max > 3) {
        return;
    }
    m.cfg = *cfg;
    set_accel(cfg->acc);

    m.pose.x_mm        = 0.0f;
    m.pose.y_mm        = 0.0f;
    m.pose.yaw_deg     = 0.0f;
    m.raw_valid        = 0;
    m.raw_last         = 0.0f;
    m.phase            = PH_IDLE;
    m.retries          = 0;
    m.res.status       = MOTION_OK;
    m.res.dx_err_mm    = 0.0f;
    m.res.dy_err_mm    = 0.0f;
    m.res.dyaw_err_deg = 0.0f;
    m.inited           = 1;
}

MotionStatus motion_exec(const MoveCmd* cmd) {
    if (!m.inited)
        return MOTION_ERR_NOT_INIT;
    if (cmd == 0)
        return MOTION_ERR_RANGE;

    MotionStatus st = MOTION_OK;
    CRIT_ENTER();
    do {
        if (s_busy) {
            st = MOTION_ERR_BUSY;
            break;
        }
        if (!imu_sample()) {
            st = MOTION_ERR_IMU;
            break;
        }

        const float dist  = sqrtf(cmd->dx_mm * cmd->dx_mm + cmd->dy_mm * cmd->dy_mm);
        const float adyaw = fabsf(cmd->dyaw_deg);
        const int is_arc  = cmd->arc_deg != 0.0f;
        const int transl  = (dist >= 0.5f) || is_arc;
        if (is_arc && (dist >= 0.5f || adyaw > 0.01f || cmd->arc_r_mm <= 0.0f)) {
            st = MOTION_ERR_RANGE;
            break;
        }
        if (transl && adyaw > 0.01f) {
            st = MOTION_ERR_RANGE;
            break;
        }

        if (!transl && adyaw < m.cfg.yaw_tol_deg) {
            m.res.status    = MOTION_OK;
            m.res.dx_err_mm = m.res.dy_err_mm = m.res.dyaw_err_deg = 0.0f;
            break;
        }

        m.tgt_yaw      = m.pose.yaw_deg + cmd->dyaw_deg;
        const float yr = m.pose.yaw_deg * D2R;
        const float c = cosf(yr), s = sinf(yr);

        /* 弧线：扫角 sweep，弧长 L=r|sweep|，曲率 κ=sweep/L。
         * 切线 dir_b=(−sinψ,cosψ), ψ=κs（ψ=0 沿车头 +y）
         * 终点偏移 = ∫dir ds = ((cosψ−1)/κ, sinψ/κ) */
        const float sweep = is_arc ? cmd->arc_deg * D2R : 0.0f;
        const float arc_L = is_arc ? cmd->arc_r_mm * fabsf(sweep) : 0.0f;
        const float arc_k = is_arc ? sweep / arc_L : 0.0f;
        float step_x      = cmd->dx_mm;
        float step_y      = cmd->dy_mm;
        if (is_arc) {
            step_x = (cosf(sweep) - 1.0f) / arc_k;
            step_y = sinf(sweep) / arc_k;
        }
        m.tgt_x = m.pose.x_mm + step_x * c - step_y * s;
        m.tgt_y = m.pose.y_mm + step_x * s + step_y * c;

        m.retries       = 0;
        m.total_ms      = 0;
        m.move_ms       = 0;
        m.res.dx_err_mm = m.res.dy_err_mm = m.res.dyaw_err_deg = 0.0f;
        m.res.status                                           = MOTION_OK;

        if (transl) {
            const uint16_t rpm = cmd->rpm ? cmd->rpm : m.cfg.default_rpm;
            if (rpm == 0 || rpm > m.cfg.wheel_max_rpm) {
                st = MOTION_ERR_RANGE;
                break;
            }
            if (!odom_ready() || odom_age_ms() > ODOM_STALE_MS) {
                st = MOTION_ERR_ODOM;
                break;
            }
            m.arc_k = is_arc ? arc_k : 0.0f;
            if (is_arc) {
                m.ux_b = 0.0f;
                m.uy_b = 1.0f;
            } else {
                m.ux_b = cmd->dx_mm / dist;
                m.uy_b = cmd->dy_mm / dist;
            }
            m.ux_w        = m.ux_b * c - m.uy_b * s;
            m.uy_w        = m.ux_b * s + m.uy_b * c;
            m.tgt_dist_mm = is_arc ? arc_L : dist;
            m.prog_mm     = 0.0f;
            m.lat_mm      = 0.0f;
            m.v_now_rpm   = 0.0f;
            m.v_cmd_rpm   = (float)rpm;
            m.ramp_ms     = cmd->ramp_ms ? (uint32_t)cmd->ramp_ms : (uint32_t)m.cfg.ramp_ms;

            /* 起步慢走段：慢走距离 = 段长 10%（上限 50mm），
             * 慢走速度 = 巡航的 12%
             * 慢走时长 = 慢走距离 / 慢走线速 */
            float ll = 0.10f * m.tgt_dist_mm;
            if (ll > 50.0f)
                ll = 50.0f;
            float lr = 0.12f * (float)rpm;
            if (lr < 1.0f)
                lr = 1.0f;
            m.launch_rpm = lr;
            m.launch_ms  = (ll > 0.0f) ? (uint32_t)(ll / (lr * MM_S_PER_RPM) * 1000.0f) : 0U;

            uint32_t t_ms = (uint32_t)(m.tgt_dist_mm / ((float)rpm * MM_S_PER_RPM) * 1000.0f);
            if (t_ms < MIN_MOVE_MS)
                t_ms = MIN_MOVE_MS;
            const uint32_t ramp   = (m.ramp_ms < t_ms) ? m.ramp_ms : t_ms;
            const uint32_t dur_ms = t_ms + ramp;
            m.timeout_ms          = cmd->timeout_ms ? cmd->timeout_ms
                                                    : dur_ms + m.cfg.settle_ms + RETRY_MARGIN_MS + 2000U;
            m.settle_left         = 0;
            m.phase               = PH_MOVE;
        } else {
            if (cmd->rpm > m.cfg.wheel_max_rpm) {
                st = MOTION_ERR_RANGE;
                break;
            }
            m.arc_k       = 0.0f;
            m.ramp_ms     = 0;
            m.turn_lim    = cmd->rpm ? (float)cmd->rpm : m.cfg.turn_max_rpm;
            m.settle_left = 0;
            m.timeout_ms  = cmd->timeout_ms
                              ? cmd->timeout_ms
                              : MIN_TURN_TIMEOUT + (uint32_t)(adyaw * (float)TURN_TIMEOUT_PER_DEG);
            m.phase       = PH_TURN;
        }
        pid_reset(transl ? 1 : 0);
        s_busy = 1;
    } while (0);
    CRIT_EXIT();
    return st;
}

void motion_abort(void) {
    CRIT_ENTER();
    if (s_busy) {
        car_move(0, 0, 0);
        finish_abort(MOTION_ERR_TIMEOUT);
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
    m.raw_valid    = 0;
    CRIT_EXIT();
}

MoveResult motion_wait(uint32_t timeout_ms) {
    const uint32_t t0 = HAL_GetTick();
    while (s_busy) {
        if (timeout_ms && (uint32_t)(HAL_GetTick() - t0) > timeout_ms) {
            motion_abort();
            break;
        }
        HAL_Delay(1);
    }
    return motion_result();
}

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
