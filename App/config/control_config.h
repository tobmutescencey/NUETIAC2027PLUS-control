#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

/* TIM4 控制周期。SysTick 以 1 ms 为单位调度 CAN。 */
#define TICK_MS                 20U
#define TICK_S                  (TICK_MS * 0.001f)
#define SAMPLE_JITTER_MS        2U
#define WHEEL_POLL_LEAD_S       0.004f /* 4 个查询时隙后，按相同顺序发送 4 帧速度指令 */
#define ODOM_DELAY_S            (TICK_S + WHEEL_POLL_LEAD_S)
#define ODOM_STALE_MS           (3U * TICK_MS)
#define CAN_CONTROL_TIMEOUT_MS  (2U * TICK_MS)
#define IMU_MAX_AGE_MS          250U
#define DEFAULT_WHEEL_RPM_LIMIT 300U
#define DEFAULT_WHEEL_ACCEL     244U
#define MOTOR_RPM_LIMIT         5000U
#define MAX_POSITION_RETRY_MM   15U
#define RETRY_MS                1200U
#define STOP_TIMEOUT_MS         600U
#define MOVE_TIMEOUT_MARGIN_MS  2000U

#endif
