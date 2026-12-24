#include "drive.h"
#include "pose_filter.h"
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
static ChassisVector estimate; /* 闭环采用的坐标。pose 始终保留独立轮算。 */
static PoseFilter filter;
static float pending_counts[WHEEL_COUNT]; /* Includes the last scan's unaligned tail. */
static float initial_heading;
static float move_yaw_origin;
static bool move_settling;
static struct {
    float x, y, trim;
    int32_t peak_mm;
} line;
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
    if (g->line_xy) {
        if ((unsigned)g->direction > RIGHT ||
            !(g->mode == DRIVE_LOCK || (g->mode == DRIVE_MOVE && g->lock))) return false;
        r->line_xy = true;
    }
    if ((unsigned)g->source.mode > LOC_FUSED) return false;
    if (g->source.mode != LOC_ENCODER &&
        (!g->line_xy || g->source.mount < 1 || g->source.mount > 4)) return false;
    r->source = g->source;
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
            g->degrees < 5U || g->degrees > BENCH_TURN_MAX_DEG ||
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

static float traveled(const DriveRequest *r, const ChassisVector *p)
{
    return r->target.x * p->x + r->target.y * p->y;
}

static bool begin(const DriveCycle *cycle)
{
    const DriveRequest *r = &cycle->request;
    const HeadingSample *s = &cycle->sample;
    start_ms = cycle->now;
    last_step = start_ms - 20U;
    settle_ms = 0U;
    move_settling = false;
    memset(&line, 0, sizeof(line));
    line.peak_mm = -1;
    move_yaw_origin = s->phase;
    memset(pending_counts,0,sizeof(pending_counts));
    memset(&filter,0,sizeof(filter));
    memset(&velocity, 0, sizeof(velocity));
    memset(&pose, 0, sizeof(pose));
    memset(&estimate, 0, sizeof(estimate));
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
        initial_heading = s->phase - move_yaw_origin;
        pose.yaw = initial_heading;
        PoseFilter_Init(&filter,pose,s->angle_ms);
        return true;
    }
    reference = s->yaw;
    return !r->hold || (s->has_angle && start_ms - s->angle_ms <= IMU_CONTROL_AGE_MS);
}

/* Only the common-time pose is committed to the EKF. Keep the newer
 * counts for braking, never use a single wheel as an angular increment. */
static bool update_filter(const DriveCycle *cycle, DriveReport *report)
{
    const DriveRequest *r = &cycle->request;
    const WheelReference *ref = &cycle->aligned;
    float raw = cycle->sample.phase - move_yaw_origin;
    float turns[WHEEL_COUNT];
    unsigned i;
    for (i=0; i<WHEEL_COUNT; ++i) pending_counts[i] += (float)cycle->encoder_delta[i];
    if (cycle->complete_frame && ref->heading_valid && ref->angle_ms != filter.last_angle_ms) {
        ChassisVector body, xy;
        bool use_xy = r->source.mode == LOC_FUSED && ref->xy_valid;
        for (i=0; i<WHEEL_COUNT; ++i)
            turns[i] = (pending_counts[i]-cycle->ahead_counts[i])*r->polarity[i]/ZDT_COUNTS_PER_TURN;
        if (!Chassis_BodyDelta(&r->travel.geometry,turns,r->strafe_scale,&body)) return false;
        if (use_xy) xy = Chassis_CenterDisplacement(ref->x,ref->y,r->source.mount,
                                                   initial_heading,ref->phase-travel.origin);
        if (!PoseFilter_Update(&filter,body,ref->phase-move_yaw_origin,ref->angle_ms,
                               use_xy ? &xy : NULL,ref->xy_ms,cycle->now-start_ms)) return false;
        memcpy(pending_counts,cycle->ahead_counts,sizeof(pending_counts));
    }
    estimate = filter.pose;
    for (i=0; i<WHEEL_COUNT; ++i)
        turns[i] = pending_counts[i]*r->polarity[i]/ZDT_COUNTS_PER_TURN;
    if (!Chassis_IntegrateScaled(&r->travel.geometry,turns,&raw,r->strafe_scale,&estimate))
        return false;
    report->kf_x_mm = (int32_t)roundf(filter.pose.x);
    report->kf_y_mm = (int32_t)roundf(filter.pose.y);
    report->kf_yaw_md = (int32_t)roundf(1000.0f*filter.pose.yaw);
    report->imu_yaw_md = (int32_t)roundf(1000.0f*raw);
    report->wheel_yaw_md = (int32_t)roundf(1000.0f*filter.wheel_yaw);
    report->kf_frames = filter.frames;
    report->kf_xy = filter.xy_updates;
    report->kf_rejected = filter.xy_rejected;
    return true;
}

static DriveStatus locate(const DriveCycle *cycle, DriveReport *report)
{
    const DriveRequest *r = &cycle->request;
    float wheel = traveled(r,&pose);
    ChassisVector xy;
    float tolerance;
    report->wheel_delta_mm = (int32_t)roundf(wheel);
    report->wheel_cross_mm = (int32_t)roundf(r->target.x ? pose.y : pose.x);
    if (r->source.mode == LOC_ENCODER) {
        if (!r->lock_heading) estimate = pose;
        return DRIVE_OK;
    }
    if (!cycle->inertial_valid) return DRIVE_XY_INVALID;
    if (cycle->now-start_ms >= 7500U) return DRIVE_XY_LIMIT;
    xy = Chassis_CenterDisplacement(cycle->inertial_x,cycle->inertial_y,r->source.mount,
                                     initial_heading,cycle->sample.phase-travel.origin);
    /* Retain the independent wheel safety checks, even if EKF gating rejects XY. */
    tolerance = fminf(200.0f, 80.0f + 0.18f*fabsf(wheel));
    if (fabsf(xy.x-pose.x)>tolerance || fabsf(xy.y-pose.y)>tolerance ||
        wheel < -40.0f || (r->distance_mm && wheel > r->distance_mm + fmaxf(50.0f,0.15f*r->distance_mm)))
        return DRIVE_XY_DISAGREE;
    if (r->source.mode == LOC_IMU) estimate = xy;
    return DRIVE_OK;
}

static void line_feedback(const DriveCycle *cycle, DriveReport *report)
{
    const DriveRequest *r = &cycle->request;
    if (r->source.mode == LOC_IMU || filter.frames) {
        const ChassisVector *aligned = r->source.mode == LOC_IMU ? &estimate : &filter.pose;
        line.x = aligned->x;
        line.y = aligned->y;
        if (line.peak_mm < 0) line.peak_mm = 0;
    }
    report->sampled_cross_mm = (int32_t)roundf(r->target.x ? line.y : line.x);
    report->along_mm = (int32_t)roundf(r->target.x ? line.x : line.y);
    if (line.peak_mm >= 0 && fabsf((float)report->sampled_cross_mm) > line.peak_mm)
        line.peak_mm = (int32_t)fabsf((float)report->sampled_cross_mm);
    report->max_cross_mm = line.peak_mm;
    report->trim_mrpm = (int32_t)(1000.0f * line.trim);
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
            /* 横移补偿属于车体系，先补偿，再按 IMU 航向投影到本段坐标。 */
            Chassis_IntegrateScaled(&r->travel.geometry, turns, &rel_yaw, r->strafe_scale, &pose);
        }
    }
    if (r->lock_heading) {
        /* Steering and turn completion always use the unwrapped JY901S phase. */
        out->fault = Heading_Update(&control,s,cycle->now,r->position_rpm);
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
        report->integral_mrpm = (int32_t)(1000.0f * control.integral.rpm);
        if (r->turn_deg && control.done) {
            out->status = DRIVE_DONE;
            return;
        }
    }
    if (r->distance_mm || r->line_xy) {
        if (r->lock_heading && r->source.mode != LOC_IMU && !update_filter(cycle,report)) {
            out->status = DRIVE_INVALID;
            return;
        }
        out->status = locate(cycle,report);
        if (out->status != DRIVE_OK) return;
        line_feedback(cycle, report);
    }
    if (r->distance_mm) {
        float progress = traveled(r,&estimate);
        float rem = (float)r->distance_mm - progress;
        float cross = r->target.x ? estimate.y : estimate.x;
        report->cross_mm = (int32_t)(cross < 0.0f ? cross - 0.5f : cross + 0.5f);
        report->goal_md = (int32_t)r->distance_mm;
        report->delta_md = (int32_t)roundf(progress);
        report->error_md = (int32_t)(rem < 0.0f ? rem - 0.5f : rem + 0.5f);
        report->peak_md = travel.valid ? (int32_t)(1000.0f * travel.peak) : -1;
        if (cycle->now - start_ms >= 30000U) {
            out->fault = TURN_TIMEOUT;
            out->status = DRIVE_FAULT;
            return;
        }
        if (!move_settling && rem <= 3.0f) {
            move_settling = true;
            settle_ms = cycle->now;
        }
        /* 停车命令与实际停止分开。总线先确认四轮速度，再读取最终位置。 */
        if (move_settling) {
            if (cycle->stopped_verified) out->status = DRIVE_DONE;
            else if (cycle->now - settle_ms >= 1200U) out->status = DRIVE_STOP_TIMEOUT;
        }
    }
}

static float move_speed(const DriveRequest *r)
{
    float rem = (float)r->distance_mm - traveled(r,&estimate);
    float speed = (float)r->position_rpm;
    const float mm_per_rpm = DRIVE_PI_F * r->travel.geometry.diameter_mm /
                             (60.0f * r->travel.geometry.motor_per_wheel);
    float decel = fminf(r->travel.brake, r->travel.ramp);
    float brake, tail, delay_rpm, short_limit;
    if (rem <= 0.0f) return 0.0f;
    /* 四轮分时读数约 100 ms 一轮，加一拍速度更新。
     * 解 s = v * delay + v² / (2a) 得到当前允许速度，横移也按未打折轮速预留。
     * 短段另外限制峰速，末端低速逼近。发出停止后不反向追位置。 */
    /* 空场调试允许更长的低速接近，另给驱动器和负载留 75 ms。 */
    delay_rpm = decel * (r->travel.cautious_stop ? 0.200f : 0.125f);
    brake = sqrtf(delay_rpm*delay_rpm + 2.0f*decel*rem/mm_per_rpm) - delay_rpm;
    short_limit = r->distance_mm <= 250U ? sqrtf(0.36f*decel*r->distance_mm/mm_per_rpm) : speed;
    tail = fmaxf(6.0f, rem * 1.35f);
    brake = fmaxf(5.0f,brake);
    if (short_limit < speed) speed = short_limit;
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

/* 左右移压住 X，前后走压住 Y，再按 IMU 航向换算为车体速度。 */
static void follow_line(const DriveRequest *r, ChassisVector *cmd, float cross)
{
    const ChassisGeometry *g = &r->travel.geometry;
    float rpm_per_mm_s = 60.0f * g->motor_per_wheel / (DRIVE_PI_F * g->diameter_mm);
    float theta = -control.error * DRIVE_PI_F / 180.0f;
    float c = cosf(theta), s = sinf(theta);
    float vy = cmd->y / r->strafe_scale;
    float vx = cmd->x;
    float bound = fminf(12.0f, 0.15f * fabsf(r->target.x ? cmd->x : cmd->y));
    /* 3 mm 死区外每偏 1 mm 以 1 mm/s 拉回，修正量随剩余速度收小。 */
    float trim = -copysignf(fmaxf(0, fabsf(cross)-3.0f),cross) * rpm_per_mm_s;
    line.trim = fmaxf(-bound, fminf(bound,trim));
    if (r->target.x) vy = line.trim;
    else vx = line.trim;
    cmd->x = c*vx + s*vy;
    cmd->y = (-s*vx + c*vy) * r->strafe_scale;
}

static bool speed_targets(const DriveCycle *cycle, DriveOutput *out)
{
    AxisTarget *axes = out->axes;
    const DriveRequest *r = &cycle->request;
    ChassisVector cmd = r->target;
    Wheels target;
    unsigned i;
    uint32_t elapsed = cycle->now - last_step;
    float limit = 15.0f;
    float ramp = 80.0f;
    uint32_t max_elapsed = 40U;

    if (r->manual) {
        limit = r->waypoint ? (float)r->position_rpm : (float)BENCH_MANUAL_MAX_RPM;
        ramp = r->travel.ramp;
        max_elapsed = 70U;
        if ((r->turn_deg && control.output == 0.0f) ||
            (r->distance_mm && move_settling)) {
            memset(&velocity, 0, sizeof(velocity));
            last_step = cycle->now;
            for (i = 0U; i < WHEEL_COUNT; ++i) axes[i].mode = AX_STOP;
            return true;
        }
        if (r->waypoint) {
            /* FP 航点已换算为车体系等效 RPM，保留三分量同时运动。 */
            if (r->travel.brake < ramp) ramp = r->travel.brake;
        } else if (r->turn_deg) {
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

    if (r->line_xy) {
        follow_line(r,&cmd,(float)out->report.sampled_cross_mm);
        out->report.trim_mrpm = (int32_t)(1000.0f * line.trim);
    }
    if (elapsed > max_elapsed || !Chassis_Mix(cmd, limit, &target) ||
        !Chassis_Ramp(&velocity, &target, ramp, (float)elapsed * 0.001f))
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
    if (cycle->request.waypoint) {
        if (!Heading_Fresh(&cycle->sample, cycle->now) ||
            cycle->sample.generation != cycle->request.travel.generation) {
            out->fault = HEADING_STALE;
            out->status = DRIVE_FAULT;
            return;
        }
    } else feedback(cycle, out);
    if (!cycle->emit || out->status != DRIVE_OK) return;
    valid = cycle->request.pulses ? position_targets(&cycle->request, out->axes)
                                  : speed_targets(cycle, out);
    if (!valid) out->status = DRIVE_INVALID;
}
