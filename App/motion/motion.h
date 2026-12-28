#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>
#include "pose.h"
#include "control_config.h"

typedef enum {
    MOTION_OK = 0,
    MOTION_ERR_RANGE,           /* 参数非法：
                                 *弧线混了dx/dy/dyaw或半径<=0；
                                 *平移+转向混用；
                                 *轮速超过上限（rpm > wheel_max_rpm） */
    MOTION_ERR_BUSY,            /* 上一段没结束 */
    MOTION_ERR_IMU,             /* IMU 帧超时（>250ms） */
    MOTION_ERR_ODOM,            /* 编码器里程计没回帧 / 过期（连续三拍无有效结算） */
    MOTION_ERR_TIMEOUT,         /* 超时，或重试后航向仍超差 */
    MOTION_ERR_NOT_INIT,
    MOTION_ERR_CAN,
    MOTION_ERR_POSITION,
    MOTION_ERR_STOP,
    MOTION_RUNNING,
} MotionStatus;

typedef enum {
    PROFILE_DEFAULT = 0,        /* 沿用配置中的运动限制 */
    PROFILE_PRECISION,
    PROFILE_NORMAL,
    PROFILE_FAST,
    PROFILE_AUTO,
    PROFILE_SPRINT,             /* 快速起步、平稳制动 */
    PROFILE_ARC_FAST,           /* 快速弧线，仅用于圆弧平移 */
} MotionProfile;

typedef struct {
    uint8_t acc;                /* Emm 驱动器加速度参数 acc，取值 1～255 */
    uint16_t wheel_max_rpm;     /* rpm / 修正量上限 */
    uint16_t default_rpm;       /* MoveCmd.rpm == 0 时用 */
    uint16_t ramp_ms;           /* 额外加速度上限为巡航速度除以加速时间 */
    float accel_mm_s2, decel_mm_s2;
    float accel_jerk_mm_s3, decel_jerk_mm_s3;
    float yaw_d_filter_ms;
    uint16_t auto_precision_mm; /* 短路径长度上限（含边界值） */
    uint16_t auto_radius_mm;    /* 小半径圆弧的半径上限（含边界值） */
    uint16_t auto_sprint_mm;    /* 前后直行自动提速的最短距离，0 表示禁用自动提速 */
    uint16_t auto_fast_mm; /* 纯前进或后退时自动选用快速模式的最短距离，0 表示禁用自动快速模式 */
    float yaw_kp;          /* 航向 P（rpm/deg） */
    float yaw_ki;          /* 航向 I（rpm/(deg·s) */
    float yaw_kd;          /* 航向 D（rpm/(deg/拍) */
    float yaw_max_rpm;     /* 平移时航向修正限幅 */
    float turn_max_rpm;    /* 原地转向最大轮速 */
    float yaw_tol_deg;     /* 航向到位容差 */
    float dist_tol_mm;     /* 平移距离到位容差（里程计口径） */
    float lat_kp;          /* 横向漂移修正（rpm/mm）*/
    float lat_max_rpm;     /* 横向修正限幅 */
    int8_t yaw_sign;       /* 取 +1 表示正向角速度 +w 使 IMU 航向角增大 */
    uint8_t retry_max;     /* 段尾航向超差重试次数（<=3） */
    uint16_t settle_ms;    /* 平移停车后等待反馈稳定的时长 */
    uint8_t position_retry_mm; /* 直线停稳后允许一次低速补偿的最大误差，0 禁用，最大 15 mm */
    float arc_fast_tol_mm;     /* 快速弧线终点容差，0 沿用 dist_tol_mm */
} MotionCfg;

#define MOTION_DEFAULT_CFG                         \
    {.acc               = DEFAULT_WHEEL_ACCEL,     \
     .wheel_max_rpm     = DEFAULT_WHEEL_RPM_LIMIT, \
     .default_rpm       = 180,                     \
     .ramp_ms           = 0,                       \
     .accel_mm_s2       = 1000.0f,                 \
     .decel_mm_s2       = 850.0f,                  \
     .accel_jerk_mm_s3  = 5000.0f,                 \
     .decel_jerk_mm_s3  = 4000.0f,                 \
     .yaw_d_filter_ms   = 40.0f,                   \
     .auto_precision_mm = 150,                     \
     .auto_radius_mm    = 250,                     \
     .auto_sprint_mm    = 800,                     \
     .auto_fast_mm      = 1900,                    \
     .yaw_kp            = 3.3f,                    \
     .yaw_ki            = 2.0f,                    \
     .yaw_kd            = 4.5f,                    \
     .yaw_max_rpm       = 70.0f,                   \
     .turn_max_rpm      = 60.0f,                   \
     .yaw_tol_deg       = 0.2f,                    \
     .arc_fast_tol_mm   = 8.0f,                    \
     .dist_tol_mm       = 3.0f,                    \
     .lat_kp            = 2.0f,                    \
     .lat_max_rpm       = 60.0f,                   \
     .yaw_sign          = 1,                       \
     .retry_max         = 2,                       \
     .settle_ms         = 150}

typedef enum { MOVE_RELATIVE, MOVE_TO_XY, MOVE_TO_YAW } MoveMode;

typedef struct {
    float dx_mm, dy_mm;        /* 按锁定航向定义的位移 */
    float dyaw_deg;            /* 相对全局目标航向；平移段必须 0，纯原地转向用 */
    uint16_t rpm;              /* 轮速：
                                * 平移/弧线=巡航 rpm，0 = 当前模式默认值；
                                * 纯转向=最大转向 rpm，0 = cfg.turn_max_rpm */
    uint32_t timeout_ms;       /* 整段超时，0 = 自动估计 */
    float arc_r_mm;            /* 弧线半径 (>0)：arc_deg != 0 时生效，此时 dx/dy 必须 0 */
    float arc_deg;             /* 弧线扫过角：+ 左弯，− 右弯 */
    uint16_t ramp_ms;          /* 本段额外加速时间约束（平移/弧线）；0 = 用 cfg.ramp_ms */
    MotionProfile profile;     /* 适用于平移和圆弧运动 */
    MoveMode mode;             /* 默认相对运动；绝对模式下相对位移、转角和弧线参数必须为零 */
    Pose target;               /* MOVE_TO_XY 只用世界系 x/y，MOVE_TO_YAW 只用绝对航向 */
} MoveCmd;

typedef enum { PH_IDLE = 0, PH_MOVE, PH_TURN, PH_SETTLE } MotionPhase;

typedef struct {
    MotionStatus status;
    MotionPhase end_phase;
    MotionProfile profile;     /* 接受指令时确定一次，段内保持不变 */
    uint32_t odom_age_ms;
    float dx_err_mm;           /* 段结束残差 = 目标 - 实测（世界系，里程计口径） */
    float dy_err_mm;
    float dyaw_err_deg;
    uint8_t retries;
    uint8_t stop_confirmed;
    float correction_mm;       /* 实际启动补偿时的平面误差，未补偿为 0 */
} MoveResult;

void motion_init(const MotionCfg* cfg);
MotionStatus motion_validate(const MoveCmd* cmd); /* 静态参数检查，不提交运动 */
MotionStatus motion_exec(const MoveCmd* cmd); /* 非阻塞提交；结果用 motion_wait/motion_result 取 */
MoveResult motion_wait(uint32_t timeout_ms);  /* 阻塞等结束；等待超时则急停并报 TIMEOUT */
void motion_abort(void);
uint8_t motion_is_busy(void);
#if ENABLE_TELEOP
void motion_lock_current_yaw(void);
uint8_t motion_recovering(void);
uint32_t motion_speed_sample(void);
#endif
void motion_reset_pose(void);                 /* 位姿与目标航向清零，下一帧建立基准 */
void motion_tick(void);                       /* 只在 TIM4 20ms 中断里调 */
Pose motion_pose(void);
float motion_dist_tol_mm(void);
MoveResult motion_result(void);

#endif
