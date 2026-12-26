#include "pose.h"
#include "control_config.h"
#include "imu.h"
#include <math.h>

float wrap180(float a) {
    while (a >= 180.0f)
        a -= 360.0f;
    while (a < -180.0f)
        a += 360.0f;
    return a;
}

uint8_t pose_update_yaw(Pose* pose, YawTracker* tracker) {
    float raw;
    if (!imu_read_yaw(&raw, IMU_MAX_AGE_MS))
        return 0;
    if (tracker->valid)
        pose->yaw_deg += wrap180(raw - tracker->last);
    tracker->last  = raw;
    tracker->valid = 1;
    return 1;
}

/* 返回同一份世界系增量 */
OdomDelta pose_integrate(Pose* pose, OdomDelta body, float x_scale) {
    const float yaw = pose->yaw_deg * D2R;
    const float c = cosf(yaw), s = sinf(yaw);
    body.dx_mm *= x_scale;
    const OdomDelta world = {body.dx_mm * c - body.dy_mm * s, body.dx_mm * s + body.dy_mm * c};
    pose->x_mm += world.dx_mm;
    pose->y_mm += world.dy_mm;
    return world;
}
