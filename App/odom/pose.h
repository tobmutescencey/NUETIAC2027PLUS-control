#ifndef NAILONG_POSE_H
#define NAILONG_POSE_H

#include "odom.h"

typedef struct {
    float x_mm, y_mm; /* 世界系，起点为原点 */
    float yaw_deg;    /* 连续角，开机方向为 0 */
} Pose;

typedef struct {
    uint8_t valid;
    float last;
} YawTracker;

#define D2R 0.0174532925f

float wrap180(float angle);
uint8_t pose_update_yaw(Pose* pose, YawTracker* tracker);
OdomDelta pose_integrate(Pose* pose, OdomDelta body, float x_scale);

#endif
