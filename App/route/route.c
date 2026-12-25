#include "route.h"
#include "can_zdt.h"
#include "stm32f4xx_hal.h"
#include <math.h>

static MotionStatus complete(RouteRunner* r, MotionStatus status) {
    r->result.status = status;
    r->result.end    = motion_pose();
    return status;
}

MotionStatus route_start(RouteRunner* r, const RouteSegment* seg) {
    if (!r || !seg || !seg->steps || seg->count <= 0 || seg->count > UINT16_MAX)
        return MOTION_ERR_RANGE;
    if (motion_is_busy())
        return MOTION_ERR_BUSY;
    for (int i = 0; i < seg->count; ++i) {
        const RouteStep* s = &seg->steps[i];
        if ((unsigned)s->mode > ROUTE_YAW
            || !isfinite(s->target.x_mm) || !isfinite(s->target.y_mm)
            || !isfinite(s->target.yaw_deg)
            || (s->mode != ROUTE_RELATIVE
                && (s->dx_mm || s->dy_mm || s->turn_deg || s->arc_deg || s->arc_r_mm))
            || (unsigned)s->profile > PROFILE_ARC_FAST
            || (s->profile == PROFILE_ARC_FAST && !s->arc_deg)
            || !isfinite(s->turn_deg) || !isfinite(s->dx_mm)
            || !isfinite(s->dy_mm) || !isfinite(s->arc_deg) || !isfinite(s->arc_r_mm)
            || (s->arc_deg && (s->dx_mm || s->dy_mm || s->arc_r_mm <= 0)))
            return MOTION_ERR_RANGE;
    }
    *r = (RouteRunner){.segment = seg, .result.status = MOTION_RUNNING};
    return MOTION_RUNNING;
}

/* 仅在主循环中调用。每次轮询一条指令，出错时记录失败的步骤。 */
MotionStatus route_poll(RouteRunner* r) {
    if (!r)
        return MOTION_ERR_RANGE;
    if (r->result.status != MOTION_RUNNING)
        return r->result.status;
    if (can_fault()) {
        if (r->waiting) {
            motion_abort();
            r->last_move = motion_result();
        }
        return complete(r, MOTION_ERR_CAN);
    }
    if (r->waiting) {
        if (motion_is_busy())
            return MOTION_RUNNING;
        const MoveResult done = motion_result();
        r->last_move          = done;
        if (done.status != MOTION_OK)
            return complete(r, done.status);
        r->waiting = 0;
    }
    if (r->result.step == r->segment->count)
        return complete(r, MOTION_OK);
    const RouteStep* s  = &r->segment->steps[r->result.step];
    const int point     = s->mode == ROUTE_XY || s->mode == ROUTE_POSE;
    const int face      = s->mode == ROUTE_YAW || s->mode == ROUTE_POSE;
    const int translate = point || s->arc_deg || s->dx_mm || s->dy_mm;
    MoveCmd c           = {0};
    if (!r->translated && translate) {
        c             = (MoveCmd){.dx_mm    = s->dx_mm,
                                  .dy_mm    = s->dy_mm,
                                  .rpm      = s->rpm,
                                  .ramp_ms  = s->ramp_ms,
                                  .profile  = s->profile,
                                  .arc_deg  = s->arc_deg,
                                  .arc_r_mm = s->arc_r_mm,
                                  .mode     = point ? MOVE_TO_XY : MOVE_RELATIVE,
                                  .target   = s->target};
        r->translated = 1;
    } else if (!r->turned && (face || s->turn_deg)) {
        c.mode     = face ? MOVE_TO_YAW : MOVE_RELATIVE;
        c.target   = s->target;
        c.dyaw_deg = s->turn_deg;
        c.rpm      = translate ? s->turn_rpm : s->rpm;
        r->turned  = 1;
    } else {
        /* 原地转向也可能引入位移，进入下一步前再验收一次绝对终点。 */
        if (s->mode == ROUTE_POSE) {
            const Pose p = motion_pose();
            r->last_move.dx_err_mm = s->target.x_mm - p.x_mm;
            r->last_move.dy_err_mm = s->target.y_mm - p.y_mm;
            if (hypotf(r->last_move.dx_err_mm, r->last_move.dy_err_mm) > motion_dist_tol_mm()) {
                r->last_move.status = MOTION_ERR_POSITION;
                return complete(r, MOTION_ERR_POSITION);
            }
        }
        ++r->result.step;
        r->translated = r->turned = 0;
        return MOTION_RUNNING;
    }
    const MotionStatus st = motion_exec(&c);
    if (st != MOTION_OK) {
        r->last_move = (MoveResult){.status = st};
        return complete(r, st);
    }
    r->waiting = 1;
    return MOTION_RUNNING;
}

RouteResult route_run(const RouteSegment* seg) {
    RouteRunner r   = {0};
    MotionStatus st = route_start(&r, seg);
    if (st != MOTION_RUNNING)
        complete(&r, st);
    while (route_poll(&r) == MOTION_RUNNING)
        HAL_Delay(1);
    return r.result;
}

MotionStatus route_step(const RouteStep* s) {
    const RouteSegment seg = {s, 1};
    return route_run(&seg).status;
}
