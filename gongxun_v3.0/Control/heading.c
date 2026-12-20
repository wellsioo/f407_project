#include "heading.h"
#include "chassis.h"
#include <math.h>

static bool recent(uint32_t now, uint32_t stamp)
{
    /* sensor 优先级高于 mission，取样过程中可能跨一个系统节拍。
     * 允许刚更新的 1 ms 超前值，仍用无符号差值处理计时器回绕。 */
    return now - stamp <= IMU_CONTROL_AGE_MS || stamp - now == 1U;
}

bool Heading_Fresh(const HeadingSample *s, uint32_t now)
{
    return s->has_angle && s->has_gyro && recent(now, s->angle_ms) && recent(now, s->gyro_ms);
}

bool Heading_Start(HeadingControl *c, const HeadingSample *s, uint32_t now,
                   HeadingGains gains, int16_t relative_deg)
{
    if (!Heading_Fresh(s,now)) return false;
    c->generation = s->generation;
    c->relative_deg = relative_deg;
    c->target = s->phase + relative_deg;
    c->error = (float)relative_deg;
    c->output = 0;
    c->best_error = fabsf(c->error);
    c->start_ms = c->progress_ms = now;
    c->stabilizing = c->done = false;
    c->gains = gains;
    return true;
}

static float clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

/* Use unwrapped yaw so +180 and -180 select opposite directions. */
static HeadingStatus turn_update(HeadingControl *c, const HeadingSample *s,
                               uint32_t now, unsigned rpm)
{
    float magnitude, pd;
    c->error = c->target - s->phase;
    magnitude = fabsf(c->error);
    if (now-c->start_ms >= 45000U) return TURN_TIMEOUT;
    if (magnitude > fabsf((float)c->relative_deg)+5.0f)
        return TURN_REVERSED;
    if (magnitude < c->best_error-0.5f) {
        c->best_error = magnitude;
        c->progress_ms = now;
    }
    if (magnitude <= 1.0f) {
        c->output = 0;
        if (fabsf(s->rate)>4.0f) {
            c->stabilizing = false;
        } else if (!c->stabilizing) {
            c->stabilizing = true;
            c->stable_ms = now;
            c->stable_angle_ms = s->angle_ms;
            c->stable_gyro_ms = s->gyro_ms;
        } else if (now-c->stable_ms>=200U &&
                   s->angle_ms-c->stable_angle_ms>=150U &&
                   s->gyro_ms-c->stable_gyro_ms>=150U) {
            c->done = true;
        }
    } else {
        c->stabilizing = false;
        pd = c->gains.kp*c->error - c->gains.kd*s->rate;
        /* Brake instead of reversing solely because of derivative action. */
        if (pd*c->error <= 0) c->output = 0;
        else if (fabsf(pd)<4.0f) c->output = c->error<0 ? -4.0f : 4.0f;
        else c->output = clamp(pd,(float)rpm);
    }
    if (!c->done && now-c->progress_ms>=2000U) return TURN_STALLED;
    return HEADING_OK;
}

/* The derivative comes from the rate packet, so crossing +/-180 does not
 * produce a spike. Keep all four wheels rolling in the requested direction. */
HeadingStatus Heading_Update(HeadingControl *c, const HeadingSample *s, uint32_t now,
                           unsigned rpm)
{
    float limit, proportional;
    if (!Heading_Fresh(s,now) || s->generation != c->generation)
        return HEADING_STALE;
    if (c->relative_deg) return turn_update(c,s,now,rpm);
    c->error = Chassis_Wrap(c->target-s->phase);
    if (fabsf(c->error)>30.0f) return HEADING_DEVIATION;
    limit = rpm*0.45f;
    if (limit>25.0f) limit = 25.0f;
    proportional = c->gains.kp*c->error;
    c->output = clamp(proportional-c->gains.kd*s->rate,limit);
    return HEADING_OK;
}
