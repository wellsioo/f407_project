#include "imu_xy.h"
#include <math.h>
#include <string.h>

/* A bad sample invalidates the run. IMU-only positioning must stop when
 * integration is interrupted. Never integrate stale acceleration over a gap. */
#define MAX_GAP_MS 25U
#define MAX_RUN_MS 8000U
#define MAX_OBSERVATION_MS 30000U
#define RAD_PER_DEG 0.01745329252f
#define GRAVITY_MM_S2 9806.65f

static void invalidate(ImuXY *xy, const char *reason)
{
    unsigned i;
    xy->valid = false;
    xy->issue = reason;
    xy->quiet_count = 0;
    for (i = 0; i < XY_CHANNELS; ++i) {
        if (xy->run[i].active) {
            xy->run[i].error = reason;
            xy->run[i].active = false;
        }
    }
}

static bool xy_recent(uint32_t now, uint32_t stamp)
{
    /* sensor 任务优先级高于 mission/debug，跨 1–2 tick 抢占时允许 stamp 略超前 now。 */
    return now - stamp <= MAX_GAP_MS || stamp - now <= 2U;
}

const char *ImuXY_Ready(const ImuXY *xy, uint32_t now)
{
    if (!xy_recent(now, xy->last)) return "frames";
    if (!xy->valid) return xy->issue ? xy->issue : "frames";
    if (xy->quiet_count < 35U || xy->last - xy->quiet_since < 700U) return "rest";
    return NULL;
}

void ImuXY_Begin(ImuXY *xy, XYChannel channel, uint32_t now)
{
    XYRun *r = &xy->run[channel];
    memset(r, 0, sizeof(*r));
    r->error = ImuXY_Ready(xy, now);
    r->active = !r->error;
    r->start = xy->last;
    r->yaw = xy->yaw;
    memcpy(r->bias, xy->mean, sizeof(r->bias));
}

static void integrate(XYRun *r, const ImuXY *xy, float x, float y, float dt, uint32_t limit_ms)
{
    unsigned i;
    float a[2], c, s, delta = xy->yaw - r->yaw;
    if (xy->last - r->start > limit_ms || fabsf(delta) > 10.0f) {
        r->error = fabsf(delta) > 10.0f ? "turn" : "long";
        r->active = false;
        return;
    }
    c = cosf(delta * RAD_PER_DEG);
    s = sinf(delta * RAD_PER_DEG);
    x -= r->bias[0];
    y -= r->bias[1];
    a[0] = (c*x - s*y) * GRAVITY_MM_S2;
    a[1] = (s*x + c*y) * GRAVITY_MM_S2;
    for (i = 0; i < 2; ++i) {
        float dv = 0.5f * (a[i] + r->previous[i]) * dt;
        r->distance[i] += (r->velocity[i] + 0.5f * dv) * dt;
        if (fabsf(r->distance[i]) > r->peak[i]) r->peak[i] = fabsf(r->distance[i]);
        r->velocity[i] += dv;
        r->previous[i] = a[i];
    }
}

/* Called at the end of a 51/52/53 group. Rotate roll and pitch out first.
 * The two remaining axes refer to the sensor's heading at the start. */
void ImuXY_Update(ImuXY *xy, const JY901S *s)
{
    unsigned i;
    uint32_t dt = s->accel_ms - xy->last;
    float roll, pitch, vertical, x, y, z, weight;
    if (s->checksum_errors != xy->bad) invalidate(xy, "gap");
    xy->bad = s->checksum_errors;
    if (!s->accel_frames || !s->gyro_frames || s->angle_ms - s->accel_ms > MAX_GAP_MS ||
        s->angle_ms - s->gyro_ms > MAX_GAP_MS) {
        invalidate(xy, "frames");
        return;
    }
    if (xy->frame == s->accel_frames) return;
    if (xy->valid && (!dt || dt > MAX_GAP_MS || s->accel_frames - xy->frame != 1U))
        invalidate(xy, "gap");
    xy->frame = s->accel_frames;
    xy->last = s->accel_ms;
    xy->yaw = s->yaw_unwrapped_deg;
    roll = s->angle_deg[0] * RAD_PER_DEG;
    pitch = s->angle_deg[1] * RAD_PER_DEG;
    vertical = sinf(roll)*s->accel_g[1] + cosf(roll)*s->accel_g[2];
    x = cosf(pitch)*s->accel_g[0] + sinf(pitch)*vertical;
    y = cosf(roll)*s->accel_g[1] - sinf(roll)*s->accel_g[2];
    z = cosf(pitch)*vertical - sinf(pitch)*s->accel_g[0];
    if (fabsf(s->angle_deg[0]) > 15 || fabsf(s->angle_deg[1]) > 15 ||
        fabsf(z-1) > 0.5f || fabsf(x) > 0.8f || fabsf(y) > 0.8f) {
        invalidate(xy, "mount");
        return;
    }
    xy->valid = true;
    if (fabsf(x) > 0.025f || fabsf(y) > 0.025f || fabsf(z-1) > 0.05f ||
        fabsf(s->gyro_dps[0]) > 3 || fabsf(s->gyro_dps[1]) > 3 || fabsf(s->gyro_dps[2]) > 3) {
        xy->quiet_count = 0;
    } else {
        if (!xy->quiet_count) xy->quiet_since = xy->last;
        if (xy->quiet_count < 100U) ++xy->quiet_count;
        weight = 1.0f / (float)xy->quiet_count;
        xy->mean[0] += (x - xy->mean[0]) * weight;
        xy->mean[1] += (y - xy->mean[1]) * weight;
    }
    for (i = 0; i < XY_CHANNELS; ++i)
        if (xy->run[i].active)
            integrate(&xy->run[i], xy, x, y, (float)dt * 0.001f,
                      i == XY_OBSERVE ? MAX_OBSERVATION_MS : MAX_RUN_MS);
}

static int32_t mm(float value)
{
    return (int32_t)(value + (value < 0 ? -0.5f : 0.5f));
}

XYResult ImuXY_Peek(const ImuXY *xy, XYChannel channel, uint32_t now)
{
    const XYRun *r = &xy->run[channel];
    XYResult out = {0};
    if (!r->active) out.status = r->error ? r->error : "reset";
    else if (!xy->valid || !xy_recent(now, xy->last)) out.status = "gap";
    if (out.status) return out;
    out.status = "live";
    out.ms = xy->last - r->start;
    out.raw_x = mm(r->distance[0]);
    out.raw_y = mm(r->distance[1]);
    out.vx = mm(r->velocity[0]);
    out.vy = mm(r->velocity[1]);
    out.peak_x = mm(r->peak[0]);
    out.peak_y = mm(r->peak[1]);
    return out;
}

XYResult ImuXY_End(ImuXY *xy, XYChannel channel, uint32_t now)
{
    XYRun *r = &xy->run[channel];
    XYResult out = ImuXY_Peek(xy,channel,now);
    float half_time;
    r->active = false;
    if (strcmp(out.status,"live")) return out;
    if (!xy->quiet_count || xy->last - xy->quiet_since < 80U) out.status = "end";
    else if (fabsf(r->velocity[0]) > 150 || fabsf(r->velocity[1]) > 150) out.status = "drift";
    else out.status = "ok";
    if (strcmp(out.status,"ok")) return out;
    /* Assuming rest at both ends, remove the displacement due to a constant
     * residual acceleration bias. This estimate is available only after stop. */
    half_time = (float)out.ms * 0.0005f;
    out.x = mm(r->distance[0] - half_time*r->velocity[0]);
    out.y = mm(r->distance[1] - half_time*r->velocity[1]);
    return out;
}
