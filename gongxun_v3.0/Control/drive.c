#include "drive.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>

#define DRIVE_PI_F 3.14159265f

/* This state belongs to one chassis and is reset after each motor preflight. */
static HeadingControl control;
static float reference;
static uint32_t start_ms, last_step, settle_ms;
static Wheels velocity;
static ChassisVector pose;
static float move_yaw_origin;
static bool move_settling;
static struct {
    float origin, delta, peak;
    uint32_t generation, first_ms;
    bool valid, updated;
} travel;

bool Drive_Prepare(const DriveGoal *g, const DriveSettings *settings, DriveRequest *r)
{
    unsigned i;
    float amplitude;
    float scale = settings->strafe_scale == 0.0f ? 1.0f : settings->strafe_scale;
    if ((unsigned)g->direction > CW || !(scale >= 0.5f && scale <= 1.5f)) return false;
    for (i = 0; i < WHEEL_COUNT; ++i) {
        if (settings->polarity[i] != 1 && settings->polarity[i] != -1) return false;
    }
    memset(r, 0, sizeof(*r));
    memcpy(r->polarity, settings->polarity, sizeof(r->polarity));
    r->strafe_scale = scale;
    r->travel = settings->travel;
    if (!r->travel.ramp) {
        const ChassisGeometry bench = {
            CHASSIS_DIAMETER_MM, CHASSIS_TRACK_MM, CHASSIS_WHEELBASE_MM, CHASSIS_MOTOR_PER_WHEEL
        };
        r->travel.geometry = bench;
        r->travel.ramp = CHASSIS_RAMP_RPM_S;
        r->travel.brake = CHASSIS_BRAKE_RPM_S;
    }
    r->position_rpm = 10U;
    amplitude = 1.0f;

    switch (g->mode) {
    case DRIVE_TURN:
        if ((g->direction != CCW && g->direction != CW) ||
            g->degrees < 5U || g->degrees > 180U ||
            g->rpm < 5U || g->rpm > BENCH_TURN_MAX_RPM)
            return false;
        r->turn_deg = g->direction == CW ? -(int16_t)g->degrees : (int16_t)g->degrees;
        r->gains = settings->turn;
        r->manual = r->telemetry = r->lock_heading = true;
        r->pulses = 0U;
        r->position_rpm = g->rpm;
        return true;
    case DRIVE_STEP:
        if (!g->pulses || g->pulses > BENCH_POSITION_MAX_PULSES) return false;
        r->pulses = g->pulses;
        break;
    case DRIVE_SPEED:
    case DRIVE_HOLD:
        if (!g->rpm || g->rpm > 15U) return false;
        r->hold = g->mode == DRIVE_HOLD;
        amplitude = (float)g->rpm;
        break;
    case DRIVE_MANUAL:
    case DRIVE_LOCK:
        if (!g->rpm || g->rpm > BENCH_MANUAL_MAX_RPM) return false;
        r->manual = true;
        r->lock_heading = g->mode == DRIVE_LOCK;
        r->telemetry = r->lock_heading || g->telemetry;
        r->gains = settings->lock;
        r->position_rpm = g->rpm;
        r->pulses = 0U;
        break;
    case DRIVE_MOVE:
        if (g->direction > RIGHT ||
            g->distance_mm < 10U || g->distance_mm > BENCH_MOVE_MAX_MM ||
            g->rpm < 5U || g->rpm > BENCH_MANUAL_MAX_RPM)
            return false;
        r->distance_mm = g->distance_mm;
        r->position_rpm = g->rpm;
        r->manual = r->telemetry = true;
        r->lock_heading = g->lock;
        r->gains = settings->lock;
        r->pulses = 0U;
        break;
    default:
        return false;
    }

    if ((r->hold || r->lock_heading) && g->direction >= CCW) return false;
    switch (g->direction) {
    case FORWARD:  r->target.x = amplitude; break;
    case BACKWARD: r->target.x = -amplitude; break;
    case LEFT:     r->target.y = amplitude; break;
    case RIGHT:    r->target.y = -amplitude; break;
    case CCW:      r->target.yaw = amplitude; break;
    case CW:       r->target.yaw = -amplitude; break;
    }
    return true;
}

static float move_traveled(const DriveRequest *r)
{
    if (r->target.x > 0.0f) return pose.x;
    if (r->target.x < 0.0f) return -pose.x;
    if (r->target.y > 0.0f) return pose.y / r->strafe_scale;
    return -pose.y / r->strafe_scale;
}

static bool begin(const DriveCycle *cycle)
{
    const DriveRequest *r = &cycle->request;
    const HeadingSample *s = &cycle->sample;
    start_ms = cycle->now;
    last_step = start_ms - 20U;
    settle_ms = 0U;
    move_settling = false;
    move_yaw_origin = s->phase;
    memset(&velocity, 0, sizeof(velocity));
    memset(&pose, 0, sizeof(pose));
    memset(&travel, 0, sizeof(travel));
    travel.valid = r->telemetry && !r->turn_deg && !r->target.yaw && Heading_Fresh(s, start_ms);
    travel.origin = s->phase;
    travel.generation = s->generation;
    travel.first_ms = s->angle_ms;
    if (r->lock_heading) {
        if (!Heading_Start(&control, s, start_ms, r->gains, r->turn_deg)) return false;
        if (r->travel.yaw_limit) {
            if (r->travel.generation != s->generation) return false;
            control.target = r->travel.heading;
            move_yaw_origin = r->travel.heading;
        }
        return true;
    }
    reference = s->yaw;
    return !r->hold || (s->has_angle && start_ms - s->angle_ms <= IMU_CONTROL_AGE_MS);
}

static void feedback(const DriveCycle *cycle, DriveOutput *out)
{
    const DriveRequest *r = &cycle->request;
    const HeadingSample *s = &cycle->sample;
    DriveReport *report = &out->report;
    report->peak_md = -1;
    if (travel.valid) {
        if (!Heading_Fresh(s, cycle->now) || s->generation != travel.generation)
            travel.valid = false;
        else if (s->angle_ms != travel.first_ms) {
            travel.updated = true;
            travel.delta = s->phase - travel.origin;
            if (fabsf(travel.delta) > travel.peak) travel.peak = fabsf(travel.delta);
        }
    }
    /* Keep the last measured delta even after a gap. peak=-1 marks the
     * whole run as unsuitable for comparing free and locked travel. */
    if (travel.updated) {
        report->delta_md = (int32_t)(1000.0f * travel.delta);
        if (travel.valid) report->peak_md = (int32_t)(1000.0f * travel.peak);
    }
    {
        float turns[WHEEL_COUNT];
        bool has_enc = false;
        unsigned i;
        for (i = 0U; i < WHEEL_COUNT; ++i) {
            if (cycle->encoder_delta[i] != 0) has_enc = true;
            turns[i] = ((float)cycle->encoder_delta[i] * (float)r->polarity[i]) / ZDT_COUNTS_PER_TURN;
        }
        if (has_enc) {
            float rel_yaw = 0.0f;
            if (Heading_Fresh(s, cycle->now))
                rel_yaw = Chassis_Wrap(s->phase - move_yaw_origin);
            Chassis_Integrate(&r->travel.geometry, turns, &rel_yaw, &pose);
        }
    }
    if (r->lock_heading) {
        out->fault = Heading_Update(&control, s, cycle->now, r->position_rpm);
        if (r->travel.yaw_limit && out->fault == HEADING_OK &&
            fabsf(control.error) > (float)r->travel.yaw_limit)
            out->fault = HEADING_DEVIATION;
        if (out->fault != HEADING_OK) {
            out->status = DRIVE_FAULT;
            return;
        }
        report->goal_md = (int32_t)(1000.0f * Chassis_Wrap(control.target));
        report->error_md = (int32_t)(1000.0f * control.error);
        if (r->turn_deg) report->delta_md = r->turn_deg * 1000 - report->error_md;
        report->output_mrpm = (int32_t)(1000.0f * control.output);
        if (r->turn_deg && control.done) {
            out->status = DRIVE_DONE;
            return;
        }
    }
    if (r->distance_mm) {
        float traveled = move_traveled(r);
        float rem = (float)r->distance_mm - traveled;
        float cross = r->target.x ? pose.y / r->strafe_scale : pose.x;
        report->cross_mm = (int32_t)(cross < 0.0f ? cross - 0.5f : cross + 0.5f);
        report->goal_md = (int32_t)r->distance_mm;
        report->delta_md = (int32_t)(traveled < 0.0f ? traveled - 0.5f : traveled + 0.5f);
        report->error_md = (int32_t)(rem < 0.0f ? rem - 0.5f : rem + 0.5f);
        report->peak_md = travel.valid ? (int32_t)(1000.0f * travel.peak) : -1;
        if (cycle->now - start_ms >= 30000U) {
            out->fault = TURN_TIMEOUT;
            out->status = DRIVE_FAULT;
            return;
        }
        {
            float stop_window = r->travel.transit ? 4.5f : 2.5f;
            uint32_t required_settle = r->travel.settle_ms ? (uint32_t)r->travel.settle_ms : 200U;
            if (!move_settling && rem <= stop_window) {
                move_settling = true;
                settle_ms = cycle->now;
            }
            if (move_settling && cycle->now - settle_ms >= required_settle)
                out->status = DRIVE_DONE;
        }
    }
}

static float move_speed(const DriveRequest *r)
{
    float stop_window = r->travel.transit ? 4.5f : 2.5f;
    float rem = (float)r->distance_mm - move_traveled(r);
    float eff_rem = rem - stop_window;
    float speed = (float)r->position_rpm;
    float mm_per_s_per_rpm, brake, tail, crawl;
    if (eff_rem <= 0.0f) return 0.0f;
    mm_per_s_per_rpm = (DRIVE_PI_F * r->travel.geometry.diameter_mm) /
                       (60.0f * r->travel.geometry.motor_per_wheel);
    brake = sqrtf(2.0f * r->travel.brake * eff_rem / mm_per_s_per_rpm);
    crawl = r->travel.transit ? 5.0f : 3.5f;
    tail = eff_rem * 1.15f + crawl;
    if (brake < speed) speed = brake;
    if (tail < speed) speed = tail;
    return speed;
}

static bool position_targets(const DriveRequest *r, AxisTarget *axes)
{
    ChassisVector cmd = r->target;
    Wheels target;
    uint16_t pulses = r->pulses;
    unsigned i;
    cmd.x *= r->position_rpm;
    cmd.y *= r->position_rpm;
    cmd.yaw = r->lock_heading ? control.output : cmd.yaw * r->position_rpm;
    if (!Chassis_Mix(cmd, BENCH_MANUAL_MAX_RPM, &target)) return false;
    for (i = 0; i < WHEEL_COUNT; ++i) {
        float rpm = target.rpm[i] * r->polarity[i];
        axes[i].mode = AX_RELATIVE;
        axes[i].target = rpm < 0 ? -(int32_t)pulses : (int32_t)pulses;
        axes[i].accel = 100;
        axes[i].limit = (uint16_t)(fabsf(rpm) + 0.5f);
        if (!axes[i].limit) return false;
    }
    return true;
}

static bool speed_targets(const DriveCycle *cycle, AxisTarget *axes)
{
    const DriveRequest *r = &cycle->request;
    ChassisVector cmd = r->target;
    Wheels target;
    unsigned i;
    uint32_t elapsed = cycle->now - last_step;
    float limit = 15.0f;
    float ramp = 80.0f;
    uint32_t max_elapsed = 40U;

    if (r->manual) {
        limit = (float)BENCH_MANUAL_MAX_RPM;
        ramp = r->travel.ramp;
        max_elapsed = 70U;
        if ((r->turn_deg && control.output == 0.0f) ||
            (r->distance_mm && move_settling)) {
            memset(&velocity, 0, sizeof(velocity));
            last_step = cycle->now;
            for (i = 0U; i < WHEEL_COUNT; ++i) axes[i].mode = AX_STOP;
            return true;
        }
        if (r->turn_deg) {
            cmd.x = 0.0f;
            cmd.y = 0.0f;
            cmd.yaw = control.output;
        } else if (r->distance_mm) {
            float speed = move_speed(r);
            cmd.x *= speed;
            cmd.y *= speed;
            cmd.yaw = r->lock_heading ? control.output : 0.0f;
        } else {
            cmd.x *= (float)r->position_rpm;
            cmd.y *= (float)r->position_rpm;
            cmd.yaw = r->lock_heading ? control.output : cmd.yaw * (float)r->position_rpm;
        }
    } else {
        if (r->hold) {
            if (!cycle->sample.has_angle || cycle->now - cycle->sample.angle_ms > IMU_CONTROL_AGE_MS)
                return false;
            cmd.yaw = Chassis_Hold(reference, cycle->sample.yaw, 0.6f, 3);
        }
        if (cycle->now - start_ms >= 360U) cmd.x = cmd.y = cmd.yaw = 0.0f;
    }

    if (elapsed > max_elapsed || !Chassis_Mix(cmd, limit, &target))
        return false;
    if (r->manual && r->distance_mm) {
        float cur_peak = 0.0f, tgt_peak = 0.0f;
        for (i = 0U; i < WHEEL_COUNT; ++i) {
            float cv = fabsf(velocity.rpm[i]);
            float tv = fabsf(target.rpm[i]);
            if (cv > cur_peak) cur_peak = cv;
            if (tv > tgt_peak) tgt_peak = tv;
        }
        if (tgt_peak < cur_peak) {
            float decel = r->travel.brake * 1.25f;
            if (decel > ramp) ramp = decel;
        }
    }
    if (!Chassis_Ramp(&velocity, &target, ramp, (float)elapsed * 0.001f))
        return false;
    last_step = cycle->now;
    for (i = 0U; i < WHEEL_COUNT; ++i) {
        float rpm = velocity.rpm[i] * r->polarity[i];
        axes[i].mode = AX_SPEED;
        axes[i].target = (int32_t)(rpm < 0.0f ? rpm - 0.5f : rpm + 0.5f);
        axes[i].accel = 100U;
    }
    return true;
}

void Drive_Update(const DriveCycle *cycle, DriveOutput *out)
{
    bool valid;
    memset(out, 0, sizeof(*out));
    if (cycle->start && !begin(cycle)) {
        out->status = DRIVE_NEED_IMU;
        return;
    }
    feedback(cycle, out);
    if (!cycle->emit || out->status != DRIVE_OK) return;
    valid = cycle->request.pulses ? position_targets(&cycle->request, out->axes)
                                  : speed_targets(cycle, out->axes);
    if (!valid) out->status = DRIVE_INVALID;
}
