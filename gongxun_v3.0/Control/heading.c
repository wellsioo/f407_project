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
    c->integral.rpm = 0;
    c->integral.sample_ms = s->angle_ms;
    return true;
}

static float clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

float Heading_PID(HeadingIntegral *i, HeadingGains gains, float error, float rate,
                  uint32_t sample_ms, float limit)
{
    uint32_t elapsed = sample_ms - i->sample_ms;
    float pd = gains.kp * error - gains.kd * rate;
    float bound = fminf(5.0f, limit * 0.30f);
    i->sample_ms = sample_ms;
    /* 只在目标附近消除持续偏差。大角度旋转和采样中断都不积累。 */
    if (gains.ki <= 0 || fabsf(error) > 8.0f || elapsed > IMU_CONTROL_AGE_MS) {
        i->rpm = 0;
        return pd;
    }
    i->rpm = clamp(i->rpm, bound);
    if (elapsed) {
        float change = gains.ki * error * (0.001f * (float)elapsed);
        /* 输出饱和时允许反向消积分，禁止继续推向饱和。 */
        if (change > 0 && pd + i->rpm < limit)
            i->rpm = fminf(bound, fminf(i->rpm + change, limit - pd));
        else if (change < 0 && pd + i->rpm > -limit)
            i->rpm = fmaxf(-bound, fmaxf(i->rpm + change, -limit - pd));
    }
    return pd + i->rpm;
}

/* Use unwrapped yaw to track the requested direction across full revolutions. */
static HeadingStatus turn_update(HeadingControl *c, const HeadingSample *s,
                               uint32_t now, unsigned rpm)
{
    const unsigned angle = (unsigned)(c->relative_deg < 0 ? -c->relative_deg : c->relative_deg);
    /* Keep the original 45 s through 180 degrees, and scale the budget for longer turns. */
    const uint32_t timeout_ms = angle > 180U ? 45000U * angle / 180U : 45000U;
    float magnitude, pid;
    c->error = c->target - s->phase;
    magnitude = fabsf(c->error);
    if (now-c->start_ms >= timeout_ms) return TURN_TIMEOUT;
    if (magnitude > angle+5.0f)
        return TURN_REVERSED;
    /* 高速掠过目标只记一次进展，反复掠过不能刷新卡滞计时。 */
    float score = (fabsf(s->rate) > 4.0f && magnitude < 1.0f) ? 1.0f : magnitude;
    if (score < c->best_error-0.5f) {
        c->best_error = score;
        c->progress_ms = now;
    }
    if (magnitude <= (angle<5.0f ? 0.35f : 1.0f)) {
        c->output = 0;
        c->integral.rpm = 0;
        c->integral.sample_ms = s->angle_ms;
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
        pid = Heading_PID(&c->integral,c->gains,c->error,s->rate,s->angle_ms,(float)rpm);
        /* Brake instead of reversing solely because of derivative action. */
        if (pid*c->error <= 0) c->output = 0;
        else if (fabsf(pid)<4.0f) c->output = c->error<0 ? -4.0f : 4.0f;
        else c->output = clamp(pid,(float)rpm);
    }
    if (!c->done && !c->stabilizing && now-c->progress_ms>=2000U) return TURN_STALLED;
    return HEADING_OK;
}

/* The derivative comes from the rate packet, so crossing +/-180 does not
 * produce a spike. Keep all four wheels rolling in the requested direction. */
HeadingStatus Heading_Update(HeadingControl *c, const HeadingSample *s, uint32_t now,
                           unsigned rpm)
{
    float limit, pid;
    if (!Heading_Fresh(s,now) || s->generation != c->generation)
        return HEADING_STALE;
    if (c->relative_deg) return turn_update(c,s,now,rpm);
    c->error = Chassis_Wrap(c->target-s->phase);
    if (fabsf(c->error)>30.0f) return HEADING_DEVIATION;
    limit = rpm*0.45f;
    if (limit>25.0f) limit = 25.0f;
    pid = Heading_PID(&c->integral,c->gains,c->error,s->rate,s->angle_ms,limit);
    c->output = clamp(pid,limit);
    return HEADING_OK;
}
