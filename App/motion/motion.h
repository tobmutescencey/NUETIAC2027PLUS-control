#ifndef MOTION_H
#define MOTION_H

#include <stdint.h>

typedef enum {
    MOTION_OK = 0,
    MOTION_ERR_RANGE,       /* 参数非法：
                             *弧线混了dx/dy/dyaw或半径<=0；
                             *平移+转向混用；
                             *rpm=0；
                             *rpm>wheel_max_rpm */
    MOTION_ERR_BUSY,        /* 上一段没结束 */
    MOTION_ERR_IMU,         /* IMU 帧超时（>250ms） */
    MOTION_ERR_ODOM,        /* 编码器里程计没回帧 / 过期（>300ms） */
    MOTION_ERR_TIMEOUT,     /* 超时，或重试后航向仍超差 */
    MOTION_ERR_NOT_INIT,
} MotionStatus;

typedef struct {
    float x_mm, y_mm;       /* 世界系，起点为原点 */
    float yaw_deg;          /* 连续角，开机方向为 0 */
} Pose;

typedef struct {
    uint8_t acc;            /* Emm acc，1..255 */
    uint16_t wheel_max_rpm; /* rpm / 修正量上限 */
    uint16_t default_rpm;   /* MoveCmd.rpm == 0 时用 */
    uint16_t ramp_ms;       /* 加速斜率：从 0 加到巡航速度需要多长时间；0 = 不限 */
    float yaw_kp;           /* 航向 P（rpm/deg） */
    float yaw_ki;           /* 航向 I（rpm/(deg·s) */
    float yaw_kd;           /* 航向 D（rpm/(deg/拍) */
    float yaw_max_rpm;      /* 平移时航向修正限幅 */
    float turn_max_rpm;     /* 原地转向最大轮速 */
    float yaw_tol_deg;      /* 航向到位容差 */
    float dist_tol_mm;      /* 平移距离到位容差（里程计口径） */
    float lat_kp;           /* 横向漂移修正（rpm/mm）*/
    float lat_max_rpm;      /* 横向修正限幅 */
    int8_t yaw_sign;        /* +1 = +w 让 IMU yaw 增大 */
    uint8_t retry_max;      /* 段尾航向超差重试次数（<=3） */
    uint16_t settle_ms;     /* 平移结束后原地稳头时长 */
} MotionCfg;

#define MOTION_DEFAULT_CFG   \
    {.acc           = 244,   \
     .wheel_max_rpm = 300,   \
     .default_rpm   = 300,   \
     .ramp_ms       = 500,   \
     .yaw_kp        = 3.3f,  \
     .yaw_ki        = 2.0f,  \
     .yaw_kd        = 4.5f,  \
     .yaw_max_rpm   = 70.0f, \
     .turn_max_rpm  = 60.0f, \
     .yaw_tol_deg   = 0.2f,  \
     .dist_tol_mm   = 3.0f,  \
     .lat_kp        = 2.0f,  \
     .lat_max_rpm   = 60.0f, \
     .yaw_sign      = 1,     \
     .retry_max     = 2,     \
     .settle_ms     = 150}

typedef struct {
    float dx_mm, dy_mm;     /* 车体系位移 */
    float dyaw_deg;         /* 相对提交时航向；平移段必须 0，纯原地转向用 */
    uint16_t rpm;           /* 轮速：
                             * 平移/弧线=巡航 rpm，0 = cfg.default_rpm；
                             * 纯转向=最大转向 rpm，0 = cfg.turn_max_rpm */
    uint32_t timeout_ms;    /* 整段超时，0 = 自动估计 */
    float arc_r_mm;         /* 弧线半径 (>0)：arc_deg != 0 时生效，此时 dx/dy 必须 0 */
    float arc_deg;          /* 弧线扫过角：+ 左弯，− 右弯 */
    uint16_t ramp_ms;       /* 本段 0→巡航斜坡（平移/弧线）；0 = 用 cfg.ramp_ms */
} MoveCmd;

typedef struct {
    MotionStatus status;
    float dx_err_mm;        /* 段结束残差 = 目标 - 实测（世界系，里程计口径） */
    float dy_err_mm;
    float dyaw_err_deg;
} MoveResult;

void motion_init(const MotionCfg* cfg);
MotionStatus motion_exec(const MoveCmd* cmd); /* 非阻塞提交；结果用 motion_wait/motion_result 取 */
MoveResult motion_wait(uint32_t timeout_ms);  /* 阻塞等结束；等待超时则急停并报 TIMEOUT */
void motion_abort(void);
void motion_reset_pose(void);                 /* 位姿清零 + yaw 从下一帧重新起算 */
void motion_tick(void);                       /* 只在 TIM4 20ms 中断里调 */
Pose motion_pose(void);
MoveResult motion_result(void);

#endif
