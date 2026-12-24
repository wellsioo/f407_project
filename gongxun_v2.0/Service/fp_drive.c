#include "fp_drive.h"
#include "pose_filter.h"
#include "robot_config.h"
#include "motor_bus.h"
#include "attitude.h"
#include "race_io.h"
#include <math.h>
#include <string.h>

/* 内部统一用前进 X、向左 Y、逆时针为正的现有底盘坐标。FP 边界翻转 Y 和航向。 */
typedef enum { REST, TRACK, BRAKING, VERIFY } DrivePhase;
static struct {
    DriveSettings settings;
    HeadingIntegral integral;
    DrivePhase phase;
    FpDriveState state;
    WheelOdometry last;
    ChassisVector pose, goal;
    PoseFilter filter;
    float yaw_zero, best;
    uint16_t rpm;
    bool target, final_positions;
    uint32_t stamp, progress, updated;
} nav;

FpDriveState FpDrive_Read(void) { return nav.state; }

static void fail(const char *why)
{
    if (nav.phase != REST) MotorBus_Abort();
    nav.state.valid = false;
    nav.state.error = why;
    nav.target = false;
}

bool FpDrive_Begin(const RaceConfig *c, uint16_t x, uint16_t y, uint16_t yaw, uint32_t now)
{
    HeadingSample h = Attitude_Heading();
    unsigned i;
    memset(&nav, 0, sizeof(nav));
    if (!MotorBus_Idle() || x > 2400U || y > 2400U || yaw >= 36000U ||
        !Heading_Fresh(&h, now)) return false;
    nav.pose.x = (float)x;
    nav.pose.y = -(float)y;
    nav.pose.yaw = -yaw * 0.01f;
    nav.yaw_zero = h.phase - nav.pose.yaw;
    PoseFilter_Init(&nav.filter,nav.pose,h.angle_ms);
    nav.state.x = x;
    nav.state.y = y;
    nav.state.yaw = yaw;
    nav.state.valid = true;
    for (i = 0; i < WHEEL_COUNT; ++i) nav.settings.polarity[i] = (int8_t)c->motor_sign[i];
    RaceIo_Travel(c, &nav.settings.travel);
    nav.settings.travel.generation = h.generation;
    nav.settings.strafe_scale = c->strafe_pct * .01f;
    nav.rpm = (uint16_t)c->travel_rpm;
    nav.settings.lock.kp = c->kp100 * .01f;
    nav.settings.lock.ki = c->ki100 * .01f;
    nav.settings.lock.kd = c->kd100 * .01f;
    return true;
}

bool FpDrive_Target(uint16_t x, uint16_t y, uint16_t yaw, uint32_t now)
{
    if (!nav.state.valid || x > 2400U || y > 2400U || yaw >= 36000U) return false;
    if (!nav.target || nav.goal.yaw != -yaw * .01f) {
        nav.integral.rpm = 0;
        nav.integral.sample_ms = Attitude_Heading().angle_ms;
    }
    if (!nav.target || nav.goal.x != (float)x || nav.goal.y != -(float)y ||
        nav.goal.yaw != -yaw*.01f) {
        nav.best = 10000.0f;
        nav.progress = now;
    }
    nav.target = true;
    nav.goal.x = (float)x;
    nav.goal.y = -(float)y;
    nav.goal.yaw = -yaw*.01f;
    nav.stamp = now;
    return true;
}

void FpDrive_Stop(void)
{
    nav.target = false;
    if (nav.phase == TRACK) {
        MotorBus_TrackStop();
        nav.phase = BRAKING;
    }
}

static bool update_pose(const HeadingSample *h)
{
    FpDriveState *s = &nav.state;
    if (nav.phase != REST) {
        WheelOdometry sample = MotorBus_TrackRead();
        if (sample.frame != nav.last.frame) {
            ChassisVector body;
            float turns[WHEEL_COUNT];
            unsigned i;
            if (!sample.aligned.heading_valid) return false;
            for (i = 0; i < WHEEL_COUNT; ++i) {
                int32_t delta = (int32_t)(sample.counts[i] - nav.last.counts[i]);
                float counts = (float)delta + nav.last.ahead_counts[i] - sample.ahead_counts[i];
                turns[i] = nav.settings.polarity[i] * counts / ZDT_COUNTS_PER_TURN;
            }
            if (!Chassis_BodyDelta(&nav.settings.travel.geometry,turns,
                                   nav.settings.strafe_scale,&body)) return false;
            /* Final positions are stationary. If the angle packet was repeated,
             * wait for a fresh one before acknowledging the final frame. */
            if (nav.phase == VERIFY && sample.aligned.angle_ms == nav.filter.last_angle_ms) {
                sample.aligned.phase = h->phase;
                sample.aligned.angle_ms = h->angle_ms;
            }
            if (sample.aligned.angle_ms != nav.filter.last_angle_ms) {
                if (!PoseFilter_Update(&nav.filter,body,sample.aligned.phase-nav.yaw_zero,
                                       sample.aligned.angle_ms,NULL,0,0)) return false;
                nav.last = sample;
            }
        }
    }
    nav.pose = nav.filter.pose;
    nav.pose.yaw = Chassis_Wrap(h->phase-nav.yaw_zero);
    if (nav.pose.x < 0 || nav.pose.x > 2400 || nav.pose.y > 0 || nav.pose.y < -2400) return false;
    s->x = (uint16_t)(nav.pose.x + .5f);
    s->y = (uint16_t)(-nav.pose.y + .5f);
    s->yaw = (uint16_t)((unsigned)(36000.5f - nav.pose.yaw * 100.0f) % 36000U);
    return true;
}

static void steer(float yaw, const HeadingSample *sample, uint32_t now)
{
    const ChassisGeometry *g = &nav.settings.travel.geometry;
    float dx = nav.goal.x - nav.pose.x, dy = nav.goal.y - nav.pose.y;
    float distance = sqrtf(dx*dx + dy*dy);
    float error = Chassis_Wrap(nav.goal.yaw - yaw);
    float quality = distance + 2.0f*fabsf(error);
    float rad = yaw * 0.01745329252f;
    float k = 60.0f*g->motor_per_wheel / (3.14159265f*g->diameter_mm);
    float v, braking, factor;
    ChassisVector demand;
    if (distance <= 6.0f && fabsf(error) <= 0.95f) { FpDrive_Stop(); return; }
    if (quality + 1.0f < nav.best) { nav.progress = now; nav.best = quality; }
    if (now - nav.progress > 1800U) { fail("fp_stall"); return; }

    /* 由剩余距离和实测减速斜率限速。小偏差时降速，保留四轮统一饱和和斜坡。 */
    braking = sqrtf(2.0f * nav.settings.travel.brake * k * distance);
    v = distance * 2.0f * k;
    if (v > braking * .72f) v = braking * .72f;
    if (v > nav.rpm) v = (float)nav.rpm;
    factor = distance > 5.0f ? v / distance : 0;
    demand.x = (cosf(rad)*dx + sinf(rad)*dy)*factor;
    demand.y = (-sinf(rad)*dx + cosf(rad)*dy)*factor*nav.settings.strafe_scale;
    demand.yaw = Heading_PID(&nav.integral, nav.settings.lock, error, sample->rate,
                             sample->angle_ms, (float)nav.rpm);
    if (nav.phase == REST) {
        if (!MotorBus_TrackBegin(&nav.settings, nav.rpm, demand, nav.stamp)) {
            fail("drive_busy");
            return;
        }
        memset(&nav.last, 0, sizeof(nav.last));
        nav.phase = TRACK;
        nav.state.busy = true;
    } else MotorBus_TrackUpdate(demand, nav.stamp);
}

void FpDrive_Poll(uint32_t now)
{
    MotorOutcome result;
    HeadingSample h = Attitude_Heading();
    if (!nav.state.valid) return;
    if (!Heading_Fresh(&h,now) || h.generation != nav.settings.travel.generation) {
        fail("imu_stale");
        return;
    }
    if (!update_pose(&h)) { fail("fp_position"); return; }
    if (nav.target && now-nav.stamp >= WAYPOINT_LEASE_MS) { fail("fp_lost"); return; }
    if (nav.phase != REST && MotorBus_Result(&result)) {
        if (!result.ok || nav.phase == TRACK) { fail("wheel_feedback"); return; }
        if (nav.phase == BRAKING) {
            nav.final_positions = result.track_sent;
            if (!(nav.final_positions ? MotorBus_TrackFinal(now) : MotorBus_CheckStopped(now))) {
                fail("drive_busy"); return;
            }
            nav.phase = VERIFY;
        } else {
            if (!update_pose(&h)) { fail("fp_position"); return; }
            if (nav.final_positions && nav.last.frame != MotorBus_TrackRead().frame) return;
            nav.phase = REST;
            nav.state.busy = false;
        }
    }
    if (nav.phase == BRAKING || nav.phase == VERIFY || !nav.target) return;
    if (nav.phase == REST || now - nav.updated >= 10U) {
        nav.updated = now;
        steer(nav.pose.yaw, &h, now);
    }
}
