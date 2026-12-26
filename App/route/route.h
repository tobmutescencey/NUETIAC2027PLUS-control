#ifndef ROUTE_H
#define ROUTE_H

#include "motion.h"
#include <stdint.h>

typedef enum { ROUTE_RELATIVE, ROUTE_XY, ROUTE_POSE, ROUTE_YAW } RouteMode;

typedef struct {
    float dx_mm;
    float dy_mm;
    float turn_deg;

    float arc_r_mm;    /* 弧线半径（>0），arc_deg != 0 时生效 */
    float arc_deg;     /* 弧线扫过角：+ 左弯，− 右弯；车头保持全局目标航向，走弧长 r*|arc_deg| */

    uint16_t rpm;      /* 本段轮速：
                        * 平移/弧线 = 巡航 rpm，
                        * 纯转向 = 最大转向 rpm；
                        * 0 = 用 MotionCfg 默认 */
    uint16_t ramp_ms;  /* 本段额外加速时间约束 ms（仅平移/弧线）；0 =用 cfg.ramp_ms */

    uint16_t turn_rpm; /* 平移之后的转向上限，0 = 使用默认值 */

    MotionProfile profile;
    RouteMode mode;

    Pose target;       /* 世界系绝对目标，ROUTE_POSE 先平移再原地转向 */
} RouteStep;

typedef struct {
    const RouteStep* steps;
    int count;
} RouteSegment;

/* 路线表的 C 初始化宏。距离单位为毫米，角度单位为度。
 * 相对全局目标航向，+X 向右，+Y 向前，正角度表示左转 */
#define ROUTE_MOVE(x, y)  {.dx_mm = (x), .dy_mm = (y), .profile = PROFILE_AUTO}
#define ROUTE_FORWARD(mm) ROUTE_MOVE(0, (mm))
#define ROUTE_BACK(mm)    ROUTE_MOVE(0, -(float)(mm))
#define ROUTE_LEFT(mm)    ROUTE_MOVE(-(float)(mm), 0)
#define ROUTE_RIGHT(mm)   ROUTE_MOVE((mm), 0)
#define ROUTE_TURN(deg)   {.turn_deg = (deg)}
#define ROUTE_ARC(r, deg) {.arc_r_mm = (r), .arc_deg = (deg), .profile = PROFILE_AUTO}
#define ROUTE_GOTO(x, y) \
    {                    \
        .mode = ROUTE_XY, .target = {.x_mm = (x), .y_mm = (y)}, \
             .profile = PROFILE_AUTO \
}
#define ROUTE_GOTO_POSE(x, y, deg) \
    {                              \
        .mode = ROUTE_POSE, .target = {(x), (y), (deg)}, \
             .profile = PROFILE_AUTO \
    }
#define ROUTE_FACE(deg)                                  \
    {                                                    \
        .mode = ROUTE_YAW, .target = {.yaw_deg = (deg) } \
    }
#define ROUTE_SEGMENT(arr) {(arr), (int)(sizeof(arr) / sizeof((arr)[0]))}

typedef struct {
    MotionStatus status; /* OK 或第一个失败步的状态 */
    uint16_t step;       /* 失败步序号；全过 = count */
    Pose end;
} RouteResult;

/* 由主循环统一管理。在轮询结束前，路线段和步骤数组必须始终有效。 */
typedef struct {
    const RouteSegment* segment;
    RouteResult result;
    MoveResult last_move;
    uint8_t waiting, next_command;
} RouteRunner;
MotionStatus route_start(RouteRunner* runner, const RouteSegment* segment);
MotionStatus route_poll(RouteRunner* runner);
MotionStatus route_step(const RouteStep* s);
RouteResult route_run(const RouteSegment* seg);

#endif
