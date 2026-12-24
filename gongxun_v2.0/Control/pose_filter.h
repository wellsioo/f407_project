#ifndef GX_POSE_FILTER_H
#define GX_POSE_FILTER_H
#include "chassis.h"
#include <stdint.h>

/* The yaw coordinate stays continuous, including turns longer than one lap.
 * Angles supplied here have already been put in the same frame as pose. */
typedef struct {
    ChassisVector pose;
    float p[3][3]; /* x mm, y mm, heading deg */
    float yaw_gain, yaw_innovation, wheel_yaw, last_imu;
    uint32_t last_angle_ms, last_xy_ms, frames, xy_updates, xy_rejected;
    bool have_xy;
} PoseFilter;

void PoseFilter_Init(PoseFilter *f, ChassisVector start, uint32_t angle_ms);
/* Once per common-time wheel frame. Optional XY is the live inertial
 * displacement in the same axes, never the after-stop corrected result. */
bool PoseFilter_Update(PoseFilter *f, ChassisVector body, float imu_yaw,
                       uint32_t angle_ms, const ChassisVector *xy,
                       uint32_t xy_ms, uint32_t elapsed_ms);
/* Propagate only the measured IMU phase change between wheel frames. */
float PoseFilter_Heading(const PoseFilter *f, float imu_yaw);
#endif
