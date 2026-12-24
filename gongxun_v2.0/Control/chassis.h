#ifndef GX_CHASSIS_H
#define GX_CHASSIS_H
#include <stdbool.h>
#include "axes.h"

/* Body axes: x forward, y left, yaw positive CCW. Wheel order FL FR RL RR.
 * Positive logical rpm propels that corner forward, before motor polarity. */
typedef struct { float x, y, yaw; } ChassisVector;
typedef struct {
    float diameter_mm, track_mm, wheelbase_mm, motor_per_wheel;
} ChassisGeometry;
typedef struct { float rpm[4]; } Wheels;

/* Relative to body centre: 150-90 mm forward and 120-140 mm left. */
#define IMU_FORWARD_MM 60.0f
#define IMU_LEFT_MM (-20.0f)
ChassisVector Chassis_CenterDisplacement(float x, float y, uint8_t mount,
                                        float initial_deg, float delta_deg);
float Chassis_Wrap(float degrees);
/* Three inputs expressed as equivalent motor rpm. Uniform speed saturation. */
bool Chassis_Mix(ChassisVector cmd, float limit, Wheels *out);
/* World velocity (mm/s, deg/s) -> motor rpm. Heading measured from world X. */
bool Chassis_World(const ChassisGeometry *g, ChassisVector world, float heading,
                   float limit, Wheels *out);
/* Inverse kinematics before rotation into world axes, in mm and degrees. */
bool Chassis_BodyDelta(const ChassisGeometry *g, const float turns[4],
                       float strafe_scale, ChassisVector *delta);
/* Integrate signed, polarity-normalized motor revolution increments.
 * Optional yaw_deg is the new absolute heading from the IMU. */
bool Chassis_Integrate(const ChassisGeometry *g, const float turns[4],
                       const float *yaw_deg, ChassisVector *pose);
/* Correct sideways slip in the body frame before rotating into world axes. */
bool Chassis_IntegrateScaled(const ChassisGeometry *g, const float turns[4],
                             const float *yaw_deg, float strafe_scale, ChassisVector *pose);
/* Limit the largest wheel delta and keep the four-wheel delta in proportion. */
bool Chassis_Ramp(Wheels *state, const Wheels *target, float rpm_s, float dt_s);
float Chassis_Hold(float target_deg, float actual_deg, float kp, float max_rpm);
#endif
