#include "route.h"

static MotionStatus run_translate(float dx_mm, float dy_mm, uint16_t rpm, uint16_t ramp_ms) {
    MoveCmd c = {.dx_mm = dx_mm, .dy_mm = dy_mm, .dyaw_deg = 0.0f, .rpm = rpm, .timeout_ms = 0,
                 .ramp_ms = ramp_ms};
    const MotionStatus st = motion_exec(&c);
    if (st != MOTION_OK)
        return st;
    return motion_wait(0).status;
}

static MotionStatus run_turn(float deg, uint16_t rpm) {
    MoveCmd c = {.dx_mm = 0.0f, .dy_mm = 0.0f, .dyaw_deg = deg, .rpm = rpm, .timeout_ms = 0};
    const MotionStatus st = motion_exec(&c);
    if (st != MOTION_OK)
        return st;
    return motion_wait(0).status;
}

/* 弧线：半径 r、扫角 deg（+左弯 −右弯），车头不转 */
static MotionStatus run_arc(float r_mm, float deg, uint16_t rpm, uint16_t ramp_ms) {
    MoveCmd c = {.dx_mm = 0.0f, .dy_mm = 0.0f, .dyaw_deg = 0.0f, .rpm = rpm, .timeout_ms = 0,
                 .arc_r_mm = r_mm, .arc_deg = deg, .ramp_ms = ramp_ms};
    const MotionStatus st = motion_exec(&c);
    if (st != MOTION_OK)
        return st;
    return motion_wait(0).status;
}

MotionStatus route_step(const RouteStep* s) {
    if (s->arc_deg != 0.0f) {
        const MotionStatus st = run_arc(s->arc_r_mm, s->arc_deg, s->rpm, s->ramp_ms);
        if (st != MOTION_OK)
            return st;
    } else if (s->dx_mm != 0.0f || s->dy_mm != 0.0f) {
        const MotionStatus st = run_translate(s->dx_mm, s->dy_mm, s->rpm, s->ramp_ms);
        if (st != MOTION_OK)
            return st;
    }
    if (s->turn_deg != 0.0f) {
        return run_turn(s->turn_deg, s->rpm);
    }
    return MOTION_OK;
}

RouteResult route_run(const RouteSegment* seg) {
    RouteResult out;
    out.status = MOTION_OK;
    out.step   = seg ? (uint16_t)seg->count : 0;
    if (seg) {
        for (int i = 0; i < seg->count; ++i) {
            const MotionStatus st = route_step(&seg->steps[i]);
            if (st != MOTION_OK) {
                out.status = st;
                out.step   = (uint16_t)i;
                break;
            }
        }
    }
    out.end = motion_pose();
    return out;
}
