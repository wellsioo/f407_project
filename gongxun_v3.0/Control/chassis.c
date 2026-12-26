#include "chassis.h"
#include <math.h>
#include <stddef.h>

#define PI_F 3.14159265358979323846f

/* Keep non-finite or physically impossible inputs out of the calculations. */
static bool valid(float v) { return v >= -1.0e7f && v <= 1.0e7f; }
static bool positive(float v) { return valid(v) && v > 0.0f; }
static bool geometry(const ChassisGeometry *g)
{
    return g && positive(g->diameter_mm) && positive(g->track_mm) &&
           positive(g->wheelbase_mm) && positive(g->motor_per_wheel);
}

float Chassis_Wrap(float angle)
{
    if (!valid(angle)) return 0;
    angle = fmodf(angle,360.0f);
    if (angle >= 180.0f) angle -= 360.0f;
    if (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* Remove the sensor's arc R(initial) * (R(delta)-I) * r after rotating
 * the integrated module displacement into the starting body frame. */
ChassisVector Chassis_CenterDisplacement(float x, float y, uint8_t mount,
                                        float initial_deg, float delta_deg)
{
    ChassisVector v = {0,0,0};
    float a = initial_deg*PI_F/180.0f, b = delta_deg*PI_F/180.0f;
    float c = cosf(a), s = sinf(a), dc = cosf(b)-1.0f, ds = sinf(b);
    float u = x, w = y;
    if (mount == 2U) { u = -y; w = x; }
    if (mount == 3U) { u = -x; w = -y; }
    if (mount == 4U) { u = y; w = -x; }
    u -= dc*IMU_FORWARD_MM - ds*IMU_LEFT_MM;
    w -= ds*IMU_FORWARD_MM + dc*IMU_LEFT_MM;
    v.x = c*u - s*w;
    v.y = s*u + c*w;
    return v;
}

float Chassis_Hold(float target, float actual, float kp, float limit)
{
    float correction;
    if (!valid(target) || !valid(actual) || !positive(kp) || !positive(limit))
        return 0;
    correction = Chassis_Wrap(target-actual)*kp;
    if (correction > limit) return limit;
    if (correction < -limit) return -limit;
    return correction;
}

bool Chassis_Mix(ChassisVector v, float limit, Wheels *out)
{
    float peak = 0;
    unsigned i;
    if (!out || !positive(limit) || !valid(v.x) || !valid(v.y) || !valid(v.yaw))
        return false;
    out->rpm[FL] = v.x - v.y - v.yaw;
    out->rpm[FR] = v.x + v.y + v.yaw;
    out->rpm[RL] = v.x + v.y - v.yaw;
    out->rpm[RR] = v.x - v.y + v.yaw;
    for (i=0;i<4;++i) {
        float a = fabsf(out->rpm[i]);
        if (a > peak) peak = a;
    }
    if (peak > limit)
        for (i=0;i<4;++i) out->rpm[i] *= limit / peak;
    return true;
}

bool Chassis_World(const ChassisGeometry *g, ChassisVector v, float yaw,
                   float limit, Wheels *out)
{
    ChassisVector cmd;
    float k, c, s;
    if (!geometry(g) || !valid(yaw)) return false;
    k = 60.0f*g->motor_per_wheel/(PI_F*g->diameter_mm);
    yaw = Chassis_Wrap(yaw)*PI_F/180.0f;
    c = cosf(yaw);
    s = sinf(yaw);
    cmd.x = (c*v.x+s*v.y)*k;
    cmd.y = (-s*v.x+c*v.y)*k;
    cmd.yaw = v.yaw*(PI_F/360.0f)*(g->track_mm+g->wheelbase_mm)*k;
    return Chassis_Mix(cmd,limit,out);
}

bool Chassis_Integrate(const ChassisGeometry *g, const float t[4],
                       const float *yaw, ChassisVector *pose)
{
    return Chassis_IntegrateScaled(g, t, yaw, 1.0f, pose);
}

bool Chassis_IntegrateScaled(const ChassisGeometry *g, const float t[4],
                             const float *yaw, float strafe_scale, ChassisVector *pose)
{
    ChassisVector body, next;
    float mid, c, s, da;
    if (!pose || (yaw && !valid(*yaw)) || !valid(pose->x) || !valid(pose->y) ||
        !valid(pose->yaw) || !Chassis_BodyDelta(g,t,strafe_scale,&body)) return false;
    da = yaw ? Chassis_Wrap(*yaw-pose->yaw) : body.yaw;
    mid = (pose->yaw+da*0.5f)*PI_F/180.0f;
    c = cosf(mid);
    s = sinf(mid);
    next.x = pose->x + c*body.x-s*body.y;
    next.y = pose->y + s*body.x+c*body.y;
    next.yaw = Chassis_Wrap(pose->yaw+da);
    if (!valid(next.x) || !valid(next.y)) return false;
    *pose = next;
    return true;
}

bool Chassis_BodyDelta(const ChassisGeometry *g, const float t[4],
                       float strafe_scale, ChassisVector *delta)
{
    float k, dx, dy, da;
    unsigned i;
    if (!geometry(g) || !t || !delta || !positive(strafe_scale)) return false;
    for (i=0;i<4;++i) if (!valid(t[i])) return false;
    k = PI_F*g->diameter_mm/(4.0f*g->motor_per_wheel);
    dx = ( t[FL]+t[FR]+t[RL]+t[RR])*k;
    dy = (-t[FL]+t[FR]+t[RL]-t[RR])*k / strafe_scale;
    da = (-t[FL]+t[FR]-t[RL]+t[RR])*k*360.0f/(PI_F*(g->track_mm+g->wheelbase_mm));
    if (!valid(dx) || !valid(dy) || !valid(da)) return false;
    delta->x = dx;
    delta->y = dy;
    delta->yaw = da;
    return true;
}

bool Chassis_Ramp(Wheels *state, const Wheels *target, float accel, float dt)
{
    float max_delta = 0, scale;
    unsigned i;
    if (!state || !target || !positive(accel) || !positive(dt)) return false;
    for (i=0;i<4;++i) {
        float delta;
        if (!valid(state->rpm[i]) || !valid(target->rpm[i])) return false;
        delta = fabsf(target->rpm[i]-state->rpm[i]);
        if (delta>max_delta) max_delta = delta;
    }
    if (max_delta <= accel*dt) { *state = *target; return true; }
    scale = accel*dt/max_delta;
    for (i=0;i<4;++i)
        state->rpm[i] += scale*(target->rpm[i]-state->rpm[i]);
    return true;
}
