#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H
#include <stdint.h>

/* CAN1 预留给机械臂的 Emm V5 地址 */
#define ARM_LIFT_ADDR 5U
#define ARM_PUSH_ADDR 6U

/* 逻辑轮序统一用于查询、驱动和故障停车 */
#define WHEEL_ADDR_LIST {2, 1, 3, 4}
#define WHEEL_SIGN_LIST {1, -1, 1, -1}
extern const uint8_t WHEEL_ADDR[4];

#define WHEEL_CIRCUMFERENCE_MM 304.8f
#define ENCODER_COUNTS_PER_REV 65536.0f
#define MM_S_PER_RPM           (WHEEL_CIRCUMFERENCE_MM / 60.0f)
#define MM_PER_CPOS_RAW        (WHEEL_CIRCUMFERENCE_MM / ENCODER_COUNTS_PER_REV)

/* 1500 mm 指令实测：前进 1450 mm，左移 1315 mm。两轴独立标定 */
#define ODOM_GAIN_Y 1.034333f
#define ODOM_GAIN_X 1.005572f
/* 斜行时车体横向位移相对纯横移的试标定系数 */
#define ODOM_DIAGONAL_X_SCALE 1.0f

#endif
