#ifndef ROUTE_H
#define ROUTE_H

#include "motion.h"
#include <stdint.h>

typedef struct {
    float dx_mm;
    float dy_mm;
    float turn_deg;

    float arc_r_mm; /* 弧线半径（>0），arc_deg != 0 时生效 */
    float arc_deg;  /* 弧线扫过角：+ 左弯，− 右弯；车头保持本段起始朝向，走弧长 r*|arc_deg| */

    uint16_t rpm; /* 本段轮速：平移/弧线 = 巡航 rpm，纯转向 = 最大转向 rpm；0 = 用 MotionCfg 默认 */
    uint16_t ramp_ms;    /* 本段起停斜坡 ms（仅平移/弧线）；0 = 用 cfg.ramp_ms */

    const char* note;
} RouteStep;

typedef struct {
    const RouteStep* steps;
    int count;
} RouteSegment;

typedef struct {
    MotionStatus status; /* OK 或第一个失败步的状态 */
    uint16_t step;       /* 失败步序号；全过 = count */
    Pose end;
} RouteResult;

MotionStatus route_step(const RouteStep* s);
RouteResult route_run(const RouteSegment* seg);

#endif
