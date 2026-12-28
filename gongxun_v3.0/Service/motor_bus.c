#include "motor_bus.h"
#include "runtime.h"
#include "board.h"
#include "serial.h"
#include "attitude.h"
#include "axis_pack.h"
#include "arm_link.h"
#include "robot_config.h"
#include <string.h>

/* One in-flight transaction, one admission slot, independent stop latch. */
typedef enum { IDLE, QUERY, CONFIG, CHECK, STILL, JOG, SPIN, DRIVE, ARM_JOB, STOPPING } Job;
typedef struct {
    Job job;
    uint8_t id, code, reverse;
    uint16_t jog_pulses;
    uint16_t spin_rpm;
    uint8_t spin_turns;
    bool confirm_distance;
    uint32_t at;
    DriveRequest drive;
    ArmRequest arm;
} Request;
static MotorNavigation navigation;
static unsigned cross_mask;
static uint32_t sample_interval[WHEEL_COUNT];
static int32_t sample_delta[WHEEL_COUNT];
static MotorOutcome working, completed;
static uint32_t encoder_at[WHEEL_COUNT], progress_at[WHEEL_COUNT];
static const uint8_t stationary_checks[] = {ZDT_BOTH_FLAGS, ZDT_SPEED};
static struct {
    uint32_t wait_since;
    uint8_t wait_ms;
    bool read_position;
} stationary;
#define STOP_RECHECK_WINDOW_MS 750U
#define STOP_POSITION_DELAY_MS 100U
#define STOP_POSITION_NOISE_COUNTS 16
static Request pending, active;
static bool occupied, stop_request;
static bool manual_armed, bus_tolerant;
static uint32_t manual_last_keep;
/* mission 只交付最新车体系速度和许可时间。bus 独占串口与累计位置。 */
static ChassisVector track_target;
static uint32_t track_stamp;
static bool track_stop;
static WheelOdometry odometry;
static unsigned odom_mask;
static uint32_t odom_counts[WHEEL_COUNT];

static WheelReference references[WHEEL_COUNT];

/* Interpolate each cumulative position back to the earliest reply. The
 * reference must come from that same instant, not the end of the scan. */
static bool align_wheels(uint32_t now, float ahead_counts[WHEEL_COUNT], WheelReference *ref)
{
    unsigned w, oldest = 0;
    uint32_t age = 0;
    for (w=0; w<WHEEL_COUNT; ++w) {
        uint32_t t = now - encoder_at[w];
        if (t > age) { age = t; oldest = w; }
    }
    for (w=0; w<WHEEL_COUNT; ++w) {
        uint32_t ahead = age - (now - encoder_at[w]);
        if (!sample_interval[w] || ahead > sample_interval[w]) return false;
        ahead_counts[w] = (float)sample_delta[w] * (float)ahead / (float)sample_interval[w];
    }
    *ref = references[oldest];
    return true;
}

static WheelReference reference_at(uint32_t now)
{
    HeadingSample h = Attitude_Heading();
    WheelReference ref = {.heading_valid=false};
    ref.phase = h.phase;
    ref.angle_ms = h.angle_ms;
    ref.heading_valid = Heading_Fresh(&h,now);
    return ref;
}

static void track_position(unsigned w, int32_t delta, uint32_t now, bool final)
{
    WheelReference ref;
    float ahead[WHEEL_COUNT] = {0};
    odom_counts[w] += (uint32_t)delta;
    odom_mask |= 1U << w;
    if (odom_mask != (1U << WHEEL_COUNT)-1U) return;
    odom_mask = 0;
    if (final) ref = reference_at(now);
    else if (!align_wheels(now,ahead,&ref)) return;
    Runtime_Lock();
    memcpy(odometry.counts, odom_counts, sizeof(odom_counts));
    memcpy(odometry.ahead_counts, ahead, sizeof(ahead));
    odometry.aligned = ref;
    ++odometry.frame;
    Runtime_Unlock();
}
#define TELEMETRY_REPLY_MS 10U
#define TELEMETRY_POLL_MS 10U
static MotorEvent events[16];
static unsigned head, tail;
static uint32_t lost;
static ZdtBus reader;
static bool opened, guarded, sent, draining;
static uint32_t last_io, sent_ms, last_tc, tx_start, last_frame;
static uint8_t cfg_data[38], cfg_used;
static bool cfg_wait, verify_x;
static uint32_t cfg_start;
static bool tx_fault;
static uint8_t ack[4], ack_count;
static uint32_t ack_ms;
static uint8_t telemetry_slot, telemetry_remaining;
/* 定距停止后先读连续两轮零速，再读四轮位置。每一步只靠新回包推进。 */
static struct {
    bool active;
    uint8_t samples, failed_id, failed_code;
    uint32_t since;
} settle;
#define STOP_SPEED_SAMPLES (2U * WHEEL_COUNT)
#define STOP_ALL_SAMPLES (STOP_SPEED_SAMPLES + WHEEL_COUNT)
static uint32_t telemetry_last_query, telemetry_last_byte;
static uint8_t cursor, stop_ids[AXIS_COUNT], stop_count;
static bool stop_batch;
static int32_t enc_last[WHEEL_COUNT], enc_delta[WHEEL_COUNT];
static const uint8_t checks[] = {ZDT_OPTIONS, ZDT_BOTH_FLAGS, ZDT_HEARTBEAT, ZDT_POSITION};

/* 单轮定圈仅用于架空测试。预检、单播相对位置、连续回读均由 bus 任务执行。 */
static const uint8_t spin_checks[] = {ZDT_OPTIONS, ZDT_BOTH_FLAGS, ZDT_HEARTBEAT, ZDT_SPEED, ZDT_POSITION};
static struct {
    ZdtReply origin;
    uint16_t ppr;
    uint32_t limit_ms, progress_ms, last_query;
    int32_t last;
    uint8_t quiet;
    bool stopped;
} spin;

static int32_t signed_reply(const ZdtReply *r)
{
    return (int32_t)(r->negative ? 0U - r->magnitude : r->magnitude);
}

bool MotorBus_Idle(void)
{
    bool idle;
    Runtime_Lock();
    idle = !occupied && !stop_request;
    Runtime_Unlock();
    return idle;
}

bool MotorBus_References(const ArmTeaching *points)
{
    bool idle;
    Runtime_Lock();
    idle = !occupied && !stop_request;
    if (idle) ArmLink_References(points);
    Runtime_Unlock();
    return idle;
}

bool MotorBus_Result(MotorOutcome *out)
{
    bool ready;
    Runtime_Lock();
    ready = !occupied && !stop_request;
    if (ready) *out = completed;
    Runtime_Unlock();
    return ready;
}

/* 独立保存终态。停车发完和驱动收包均不能把一次失败改成成功。 */
static void remember(MotorEventKind kind)
{
    if (kind == MOTOR_WHEEL || kind == MOTOR_STOPPED || kind == MOTOR_ALL_STOPPED)
        return;
    working.reason = kind;
    working.ok = false;
    if (kind == MOTOR_ARM) {
        working.arm = *ArmLink_Report();
        working.ok = working.arm.error == ARM_OK && !working.arm.moving;
    } else if (kind == MOTOR_TURN_DONE) {
        working.ok = true;
    } else if (kind == MOTOR_MOVE_DONE) {
        working.error_mm = navigation.report.error_md;
        working.cross_mm = navigation.report.cross_mm;
        working.ok = true;
    }
}

static void event(MotorEventKind kind, const ZdtReply *reply)
{
    unsigned next = (head + 1U) % 16U;
    MotorEvent *e = &events[head];
    remember(kind);
    Runtime_Lock();
    if (next == tail) {
        ++lost;
        Runtime_Unlock();
        return;
    }
    Runtime_Unlock();
    /* Only this task advances head. Publish after populating every field. */
    memset(e, 0, sizeof(*e));
    e->kind = kind;
    if (kind == MOTOR_STOP_TIMEOUT) {
        e->reply.address=settle.failed_id ? settle.failed_id : axis_id[settle.samples % WHEEL_COUNT];
        e->reply.command=settle.failed_code ? settle.failed_code :
            (settle.samples < STOP_SPEED_SAMPLES ? ZDT_SPEED : ZDT_POSITION);
    }
    if (kind == MOTOR_ARM) e->arm = *ArmLink_Report();
    if (kind == MOTOR_SPIN_BEGIN || kind == MOTOR_SPIN_END) {
        e->spin_ppr = spin.ppr;
        e->spin_turns = active.spin_turns;
        e->rpm = active.spin_rpm;
        e->direction = active.reverse ? '-' : '+';
    }
    if (kind == MOTOR_TURN_DONE) {
        e->delta_md = navigation.report.delta_md;
        e->error_md = navigation.report.error_md;
    }
    if (kind == MOTOR_MOVE_DONE || kind == MOTOR_TRAVEL_LOCK || kind == MOTOR_TRAVEL_FREE) {
        e->source = active.drive.source;
        e->line_xy = active.drive.line_xy;
        e->automatic = active.drive.travel.yaw_limit != 0;
        e->wheel_delta_mm = navigation.report.wheel_delta_mm;
        e->wheel_cross_mm = navigation.report.wheel_cross_mm;
        e->rpm = active.drive.position_rpm;
    }
    if (kind == MOTOR_MOVE_DONE) {
        ChassisVector v = active.drive.target;
        e->direction = v.x > 0 ? 'f' : v.x < 0 ? 'b' : v.y > 0 ? 'l' : 'r';
        e->target_mm = active.drive.distance_mm;
        e->diameter_um = (int32_t)(active.drive.travel.geometry.diameter_mm * 1000.0f + 0.5f);
        e->ratio_milli = (int32_t)(active.drive.travel.geometry.motor_per_wheel * 1000.0f + 0.5f);
        e->strafe_pct = (uint16_t)(active.drive.strafe_scale * 100.0f + 0.5f);
        e->cross_mm = navigation.report.cross_mm;
        e->max_cross_mm = navigation.report.max_cross_mm;
        e->peak_md = navigation.report.peak_md;
        e->delta_md = navigation.report.delta_md;
        e->error_md = navigation.report.error_md;
    }
    if (kind == MOTOR_TRAVEL_FREE || kind == MOTOR_TRAVEL_LOCK) {
        e->max_cross_mm = active.drive.line_xy ? navigation.report.max_cross_mm : -1;
        e->cross_mm = navigation.report.sampled_cross_mm;
        ChassisVector v = active.drive.target;
        e->direction = v.x > 0 ? 'f' : v.x < 0 ? 'b' : v.y > 0 ? 'l' : 'r';
        e->rpm = active.drive.position_rpm;
        e->delta_md = navigation.report.delta_md;
        e->peak_md = navigation.report.peak_md;
    }
    if (kind != MOTOR_REPLY && kind != MOTOR_SPIN_END && reply == &reader.reply) {
        e->rx_len = reader.used;
        memcpy(e->rx, reader.rx, reader.used);
    }
    if (reply) e->reply = *reply;
    Runtime_Lock();
    head = next;
    Runtime_Unlock();
}

bool MotorBus_Next(MotorEvent *out, uint32_t *dropped)
{
    Runtime_Lock();
    if (tail == head) {
        Runtime_Unlock();
        return false;
    }
    *out = events[tail];
    tail = (tail + 1U) % 16U;
    *dropped = lost;
    lost = 0;
    Runtime_Unlock();
    return true;
}

MotorNavigation MotorBus_Navigation(void)
{
    MotorNavigation snapshot;
    Runtime_Lock();
    snapshot = navigation;
    Runtime_Unlock();
    return snapshot;
}

void MotorBus_Stop(void)
{
    Runtime_Lock();
    stop_request = true;
    pending.job = IDLE;
    Runtime_Unlock();
}

void MotorBus_Abort(void)
{
    Runtime_Lock();
    if (occupied) {
        stop_request = true;
        pending.job = IDLE;
    }
    Runtime_Unlock();
}

void MotorBus_SetTolerant(bool enabled)
{
    Runtime_Lock();
    bus_tolerant = enabled;
    Runtime_Unlock();
}

static bool submit(Request r)
{
    bool accepted;
    Runtime_Lock();
    accepted = !occupied && !stop_request;
    if (accepted) {
        occupied = true;
        pending = r;
        if (r.job == DRIVE) {
            navigation.distance_valid = false;
            navigation.observer_mount = 0;
        }
        if (r.job == DRIVE && r.drive.waypoint) {
            track_stop = false;
            track_target = r.drive.target;
            track_stamp = r.at;
            odom_mask = 0;
            memset(odom_counts, 0, sizeof(odom_counts));
            memset(&odometry, 0, sizeof(odometry));
        }
        manual_armed = r.job == SPIN || (r.job == DRIVE && r.drive.manual) ||
                       (r.job == ARM_JOB && Arm_IsMotion(&r.arm));
        manual_last_keep = r.at;
    }
    Runtime_Unlock();
    return accepted;
}

void MotorBus_Keep(uint32_t now)
{
    Runtime_Lock();
    if (manual_armed && !stop_request && now - manual_last_keep < MANUAL_LEASE_MS)
        manual_last_keep = now;
    Runtime_Unlock();
}

bool MotorBus_Query(uint8_t id, uint8_t code, uint32_t now)
{
    Request r = {.job = IDLE};
    if (!id) return false;
    r.job = code == 0x42U ? CONFIG : QUERY;
    r.id = id;
    r.code = code;
    r.at = now;
    return submit(r);
}

bool MotorBus_CheckStopped(uint32_t now)
{
    Request r = {.job = STILL};
    r.at = now;
    return submit(r);
}

/* 定距已连续零速并读回末位置，或自动定角已稳定并持续采集四轮位置后，复查停轮。 */
bool MotorBus_ConfirmDistanceStop(uint32_t now)
{
    Request r = {.job = STILL, .confirm_distance = true};
    r.at = now;
    return submit(r);
}

bool MotorBus_Scan(uint32_t now)
{
    Request r = {.job = IDLE};
    r.job = CHECK;
    r.at = now;
    return submit(r);
}

bool MotorBus_Jog(uint8_t id, bool reverse, uint16_t pulses, uint32_t now)
{
    Request r = {.job = IDLE};
    if (!id || id > WHEEL_COUNT || !pulses || pulses > BENCH_POSITION_MAX_PULSES)
        return false;
    r.job = JOG;
    r.at = now;
    r.id = id;
    r.reverse = reverse;
    r.jog_pulses = pulses;
    return submit(r);
}

bool MotorBus_Spin(uint8_t id, bool reverse, uint8_t turns, uint16_t rpm, uint32_t now)
{
    Request r = {.job = SPIN};
    if (!id || id > WHEEL_COUNT || axis_id[id-1U] != id || !turns || turns > 20U ||
        rpm < 10U || rpm > BENCH_MANUAL_MAX_RPM) return false;
    r.at = now;
    r.id = id;
    r.reverse = reverse;
    r.spin_turns = turns;
    r.spin_rpm = rpm;
    return submit(r);
}

bool MotorBus_Arm(const ArmRequest *request, uint32_t now)
{
    Request r = {.job = ARM_JOB};
    unsigned i, matches = 0;
    if (!Arm_Valid(request) || !request->id) return false;
    for (i=0; i<AXIS_COUNT; ++i) {
        if (axis_id[i] == request->id) {
            if (i < WHEEL_COUNT) return false;
            ++matches;
        }
    }
    if (matches != 1U) return false;
    r.arm = *request;
    r.id = request->id;
    r.at = now;
    return submit(r);
}

bool MotorBus_Drive(const DriveGoal *goal, const DriveSettings *settings, uint32_t now)
{
    Request r = {.job = IDLE};
    if (!Drive_Prepare(goal, settings, &r.drive)) return false;
    r.job = DRIVE;
    r.at = now;
    return submit(r);
}

bool MotorBus_TrackBegin(const DriveSettings *settings, uint16_t rpm, ChassisVector demand,
                         uint32_t stamp)
{
    DriveGoal goal = {.mode=DRIVE_MANUAL, .direction=FORWARD, .telemetry=true};
    Request r = {.job=DRIVE};
    goal.rpm = rpm;
    if (!Drive_Prepare(&goal, settings, &r.drive)) return false;
    r.drive.target = demand;
    r.drive.waypoint = true;
    r.at = stamp;
    return submit(r);
}

void MotorBus_TrackUpdate(ChassisVector demand, uint32_t stamp)
{
    Runtime_Lock();
    track_target = demand;
    track_stamp = stamp;
    Runtime_Unlock();
}

WheelOdometry MotorBus_TrackRead(void)
{
    WheelOdometry sample;
    Runtime_Lock();
    sample = odometry;
    Runtime_Unlock();
    return sample;
}

void MotorBus_TrackStop(void)
{
    Runtime_Lock();
    track_stop = true;
    Runtime_Unlock();
}

bool MotorBus_TrackFinal(uint32_t now)
{
    Request r = {.job=STILL, .code=ZDT_POSITION};
    r.at = now;
    return submit(r);
}

/* 只读惯性记录与定位控制分开。定距结束或中止时冻结末次采样。 */
static void finish_observation(void)
{
    if (navigation.observer_mount && !navigation.observer_status) {
        XYResult sample = Attitude_ObservedXY(true, Board_Millis(), navigation.observer_mount, 0.0f);
        Runtime_Lock();
        navigation.observer_status = sample.status;
        navigation.observer_x = sample.x;
        navigation.observer_y = sample.y;
        Runtime_Unlock();
    }
}

static void finish(void)
{
    finish_observation();
    Runtime_Lock();
    navigation.mode = NAV_IDLE;
    Runtime_Unlock();
    active.job = IDLE;
    sent = false;
    cfg_wait = verify_x = false;
    zdt_cancel(&reader);
    Runtime_Lock();
    manual_armed = false;
    completed = working;
    occupied = false;
    Runtime_Unlock();
}

static void start_stop(void)
{
    unsigned i;
    bool arm = active.job == ARM_JOB;
    if (active.job == STOPPING) return;
    finish_observation();
    /* Abort a moving arm first. An idle emergency stop covers all axes.
     * Preserve the established four-frame stop for chassis transactions. */
    stop_count = 0;
    if (arm) {
        if (ArmLink_Report()->error == ARM_OK) {
            if (active.arm.action == ARM_RUN && ArmLink_InMotion()) ArmLink_EndRun();
            else ArmLink_Fail(ARM_CANCELED);
        }
        event(MOTOR_ARM, NULL);
        stop_ids[stop_count++] = active.id;
    }
    for (i=0; i<((arm || active.job == IDLE) ? AXIS_COUNT : WHEEL_COUNT); ++i)
        if (axis_id[i] && (!arm || axis_id[i] != active.id))
            stop_ids[stop_count++] = axis_id[i];
    if (active.job == SPIN) {
        stop_count = 1;
        stop_ids[0] = active.id;
    }
    stop_batch = !arm && stop_count == WHEEL_COUNT;
    Runtime_Lock();
    manual_armed = false;
    Runtime_Unlock();
    if (active.job==DRIVE && sent && active.drive.telemetry && !active.drive.waypoint &&
        !active.drive.turn_deg && !active.drive.distance_mm && !active.drive.target.yaw)
        event(active.drive.lock_heading ? MOTOR_TRAVEL_LOCK : MOTOR_TRAVEL_FREE,NULL);
    zdt_cancel(&reader);
    Runtime_Lock();
    navigation.mode = NAV_IDLE;
    Runtime_Unlock();
    active.job = STOPPING;
    sent = false;
    cfg_wait = verify_x = false;
    cursor = 0;
}

/* A successful enqueue or a receipt ACK does not indicate physical arrival. */
static bool transmit(const uint8_t *bytes, uint8_t n, uint32_t now)
{
    bool ok;
    Runtime_Lock();
    ok = !stop_request && Serial_Write(PORT_MOTOR,bytes,n);
    Runtime_Unlock();
    if (ok) {
        tx_start = now;
        draining = true;
        guarded = true;
        last_io = now;
    }
    return ok;
}

static bool check_safe(const ZdtReply *reply)
{
    uint32_t v = reply->magnitude;
    switch (reply->command) {
    case ZDT_OPTIONS:
        return Axes_Match(reply->address,v);
    case ZDT_BOTH_FLAGS: /* encoder ready/calibrated, enabled, no fault or homing */
        return (v & 0x3F8DU) == 0x0301U; /* also reject power loss */
    case ZDT_SPEED: return v == 0U;
    case ZDT_HEARTBEAT: return v == 0U || (v >= 80U && v <= 500U);
    default: return false;
    }
}

static void read_done(uint32_t now)
{
    const ZdtReply *r = &reader.reply;
    bool ok = reader.state == ZDT_READY;
    MotorEventKind error = reader.state == ZDT_TIMEOUT ? MOTOR_TIMEOUT : MOTOR_REJECTED;
    if (reader.state == ZDT_REJECTED && reader.used == 4U &&
        reader.rx[0] == r->address && reader.rx[1] == r->command && reader.rx[3] == 0x6BU) {
        if (reader.rx[2] == 0xE2U) error = MOTOR_DRIVER_E2;
        if (reader.rx[2] == 0xEEU) error = MOTOR_DRIVER_EE;
    }
    if (active.job==QUERY && r->command==ZDT_OPTIONS && active.code!=ZDT_OPTIONS) {
        if (ok && (r->magnitude & 2U ? !Axes_X(r->address) : Axes_X(r->address))) ++cursor;
        else { event(ok ? MOTOR_CHECK_FAILED : error,r); finish(); }
        zdt_cancel(&reader);
        return;
    }
    if (ok && Axes_X(r->address) && active.job!=QUERY && !zdt_normalize_x(&reader.reply)) {
        ok=false; error=MOTOR_REJECTED;
    }
    if (active.job==CHECK || active.job==QUERY)
        event(ok ? MOTOR_REPLY : error, r);
    if (active.job==QUERY && ok && r->command==ZDT_POSITION) {
        ZdtReply q=*r;
        if ((!Axes_X(r->address) || zdt_normalize_x(&q)) && q.magnitude<=INT32_MAX) {
            working.ok=true;
            working.read_position=signed_reply(&q);
        }
    }
    if (active.job==CHECK) {
        if (++cursor == 3U*WHEEL_COUNT) {
            event(MOTOR_WHEELS_END,NULL);
            finish();
        }
    } else if (active.job == STILL) {
        bool final = active.code == ZDT_POSITION;
        if (final && cursor >= 2U * WHEEL_COUNT) {
            unsigned w = cursor - 2U * WHEEL_COUNT;
            int32_t delta = (int32_t)((uint32_t)signed_reply(r) - (uint32_t)enc_last[w]);
            if (!ok || r->command != ZDT_POSITION || delta < -65536 || delta > 65536) {
                event(MOTOR_ENCODER_LOST, NULL);
                finish();
            } else {
                if (w == 0U) odom_mask = 0; /* flush any unfinished scan */
                track_position(w, delta, now, true);
                if (++cursor == 3U * WHEEL_COUNT) {
                    working.ok = true;
                    finish();
                }
            }
        } else if (active.confirm_distance && ok &&
                   (stationary.read_position || (r->command == ZDT_SPEED && r->magnitude))) {
            unsigned wheel = cursor/2U;
            bool stable = false;
            if (stationary.read_position && r->command == ZDT_POSITION) {
                int32_t change = (int32_t)((uint32_t)signed_reply(r) - (uint32_t)enc_last[wheel]);
                stable = change >= -STOP_POSITION_NOISE_COUNTS && change <= STOP_POSITION_NOISE_COUNTS;
            }
            stationary.read_position = r->command == ZDT_SPEED && r->magnitude == 1U;
            if (stable) {
                if (++cursor == 2U * WHEEL_COUNT) {
                    working.ok = true;
                    finish();
                }
            } else if (now-active.at < STOP_RECHECK_WINDOW_MS) {
                /* 单个 ±1 RPM 可能是测速量化。用 100 ms 后的位置确认轮子没继续转。 */
                stationary.wait_since = now;
                stationary.wait_ms = stationary.read_position ? STOP_POSITION_DELAY_MS : 50U;
            } else {
                event(MOTOR_CHECK_FAILED, r);
                start_stop();
            }
        } else if (!ok || !check_safe(r)) {
            event(ok ? MOTOR_CHECK_FAILED : error, r);
            if (active.confirm_distance) start_stop();
            else finish();
        } else if (++cursor == 2U * WHEEL_COUNT && !final) {
            working.ok = true;
            finish();
        }
    } else if (active.job==QUERY) finish();
    else if (!ok || (r->command != ZDT_POSITION && !check_safe(r))) {
        if (ok && r->command == ZDT_HEARTBEAT) event(MOTOR_HEARTBEAT,r);
        else event(ok ? MOTOR_CHECK_FAILED : error,r);
        finish();
    } else {
        if (r->command==ZDT_OPTIONS) {
            Axes_WheelType(r->address,r->magnitude);
            if (Axes_X(r->address) && (active.job==JOG || active.job==DRIVE)) {
                verify_x=true;
                active.id=r->address;
            }
        }
        if (active.job == SPIN) {
            if (r->command==ZDT_OPTIONS) spin.ppr=(r->magnitude & 1U) ? 6400U : 3200U;
            if (r->command == ZDT_OPTIONS && !Axes_X(r->address) && cfg_data[4] != ((r->magnitude & 1U) ? 0x32U : 0x19U)) {
                event(MOTOR_SPIN_CONFIG,NULL);
                finish();
                return;
            }
            if (r->command == ZDT_POSITION) spin.origin = *r;
        }
        if (active.job == DRIVE && r->command == ZDT_POSITION) {
            unsigned w = cursor / 4U;
            if (w < WHEEL_COUNT) {
                enc_last[w] = signed_reply(r);
                enc_delta[w] = 0;
            }
        }
        ++cursor;
    }
    zdt_cancel(&reader);
}

static void read_start(uint8_t id, uint8_t code, uint32_t now)
{
    uint8_t tx[3];
    if (!zdt_begin(&reader,id,code,now,50,tx) || !transmit(tx,3,now)) {
        event(MOTOR_TX,NULL);
        finish();
    }
}

static void config_step(uint32_t now)
{
    if (!cfg_wait) {
        uint8_t cmd[4] = {0,0x42,0x6C,0x6B};
        cmd[0] = active.id;
        if (!transmit(cmd,4,now)) {
            event(MOTOR_CFG_TX,NULL);
            finish();
        } else {
            cfg_wait = true;
            cfg_start = now;
            cfg_used = 0;
        }
    } else if (cfg_used>=33U && cfg_used>=cfg_data[2] && now-last_io>=2U) {
        ZdtEmmConfig cfg;
        bool x=cfg_used==37U;
        bool valid=now-cfg_start<60U && cfg_data[0]==active.id &&
            (x ? zdt_parse_x_config(cfg_data,cfg_used,&cfg) : zdt_parse_emm_config(cfg_data,cfg_used,&cfg));
        if (verify_x) {
            cfg_wait=verify_x=false;
            if (!valid || !x || cfg.microsteps!=16U || cfg.response!=1U) {
                event(MOTOR_CFG_INVALID,NULL); finish();
            }
            return;
        }
        if (valid && (active.job!=SPIN || x==Axes_X(active.id))) {
            ZdtReply r = {0};
            if (active.job == SPIN) {
                cfg_wait = verify_x = false;
                if (cfg.microsteps != 16U || cfg.response != 1U || (!x && cfg_data[5] > 5U)) {
                    event(MOTOR_SPIN_CONFIG,NULL);
                    finish();
                } else {
                    spin.ppr = (cfg_data[4] == 0x32U ? 400U : 200U) * cfg.microsteps;
                    ++cursor;
                }
                return;
            }
            r.address = active.id;
            r.command = 0x42U;
            r.magnitude = ((uint32_t)cfg.microsteps<<8) | cfg.response;
            event(MOTOR_REPLY,&r);
        } else event(MOTOR_CFG_INVALID,NULL);
        finish();
    } else if (now-cfg_start>=60U) {
        event(MOTOR_CFG_TIMEOUT,NULL);
        finish();
    }
}

/* Optional 4-byte native receipt. Missing receipts are not proof of success.
 * The AA response can carry the subcommand. Reject faults or foreign traffic. */
static bool receipt(uint8_t byte, uint32_t now)
{
    uint8_t expected = (active.job == JOG || active.job == SPIN) ? active.id : axis_id[0];
    uint8_t code = active.job == DRIVE && !active.drive.pulses ? 0xF6U : 0xFDU;
    if (!ack_count) ack_ms = now;
    ack[ack_count++] = byte;
    if (ack_count < 4U) return true;
    ack_count = 0;
    if (active.job == DRIVE && (active.drive.turn_deg || active.drive.distance_mm) && ack[1] == 0xFEU)
        return ack[0]==expected && ack[2]==0x02U && ack[3]==0x6BU;
    return ack[0] == expected && (ack[1] == code ||
           (active.job == DRIVE && ack[1] == 0xAAU)) &&
           (ack[2] == 0x02U || (code == 0xFDU && ack[2] == 0x9FU)) &&
           ack[3] == 0x6BU;
}

/* Distinguish tagged readbacks from action ACKs before passing bytes to
 * either decoder. A late readback must never be treated as a motion ACK. */
static bool motor_reply(uint8_t byte, uint32_t now)
{
    if (active.job == SPIN || (active.job == DRIVE && active.drive.telemetry)) {
        if (telemetry_remaining && now-telemetry_last_byte>=5U) telemetry_remaining = 0U;
        if (telemetry_remaining) {
            zdt_feed(&reader,byte,now);
            telemetry_last_byte = now;
            --telemetry_remaining;
            return true;
        }
        if (ack_count==1U && (byte==ZDT_SPEED || byte==ZDT_POSITION || byte==ZDT_PHASE_MA)) {
            zdt_feed(&reader,ack[0],now);
            zdt_feed(&reader,byte,now);
            telemetry_remaining = byte==ZDT_PHASE_MA ? 3U : byte==ZDT_SPEED ? 4U : 6U;
            telemetry_last_byte = now;
            ack_count = 0U;
            return true;
        }
    }
    return receipt(byte,now);
}

static void restart_stop_check(void)
{
    settle.failed_id=axis_id[settle.samples % WHEEL_COUNT];
    settle.failed_code=settle.samples < STOP_SPEED_SAMPLES ? ZDT_SPEED : ZDT_POSITION;
    settle.samples=0;
}

static void record_telemetry(const ZdtReply *r, uint32_t now)
{
    unsigned w;
    ZdtReply normalized=*r;
    if (Axes_X(r->address) && !zdt_normalize_x(&normalized)) {
        event(MOTOR_ENCODER_LOST,NULL); start_stop(); return;
    }
    r=&normalized;
    if (r->command==ZDT_PHASE_MA && Axes_Overload(r->address,r->magnitude)) {
        event(MOTOR_OVERLOAD,r);
        start_stop();
        return;
    }
    event(MOTOR_WHEEL, r);
    if (settle.active && active.job == DRIVE && active.drive.distance_mm) {
        if (settle.samples >= STOP_ALL_SAMPLES ||
            axis_id[settle.samples % WHEEL_COUNT] != r->address) return;
        if (settle.samples < STOP_SPEED_SAMPLES) {
            if (r->command != ZDT_SPEED) return;
            if (r->magnitude) restart_stop_check();
            else ++settle.samples;
            return;
        }
        if (r->command != ZDT_POSITION) return;
        ++settle.samples;
    }
    if (active.job != DRIVE || (!active.drive.distance_mm && !active.drive.waypoint &&
        !active.drive.line_xy && !active.drive.travel.yaw_limit) ||
        r->command != ZDT_POSITION) return;
    for (w = 0U; w < WHEEL_COUNT; ++w) {
        if (axis_id[w] == r->address) {
            int32_t pos = signed_reply(r);
            int32_t delta = (int32_t)((uint32_t)pos - (uint32_t)enc_last[w]);
            /* 每轮预计约 100 ms 更新一次。突跳一整圈或从未更新都不能当里程。 */
            if ((settle.active || active.drive.travel.yaw_limit || active.drive.waypoint ||
                 active.drive.line_xy) &&
                (delta < -65536 || delta > 65536)) {
                event(MOTOR_ENCODER_LOST, NULL);
                start_stop();
                return;
            }
            sample_interval[w] = now - encoder_at[w];
            sample_delta[w] = delta;
            encoder_at[w] = now;
            references[w] = reference_at(now);
            if (active.drive.waypoint) track_position(w,delta,now,false);
            else cross_mask |= 1U << w;
            if (delta > 8 || delta < -8) progress_at[w] = now;
            enc_delta[w] = (int32_t)((uint32_t)enc_delta[w] + (uint32_t)delta);
            enc_last[w] = pos;
            break;
        }
    }
}

static void telemetry_step(uint32_t now, uint32_t remaining_ms)
{
    uint8_t tx[3], id, code;
    zdt_poll(&reader,now);
    if (reader.state == ZDT_READY) record_telemetry(&reader.reply, now);
    else if (settle.active && (reader.state == ZDT_TIMEOUT || reader.state == ZDT_REJECTED))
        restart_stop_check(); /* 丢包后重新建立连续静止证据 */
    if (active.job != DRIVE) return;
    if (reader.state != ZDT_WAITING) zdt_cancel(&reader);
    if (reader.state != ZDT_IDLE || draining || ack_count || now-last_io<4U ||
        now-telemetry_last_query<TELEMETRY_POLL_MS ||
        remaining_ms<TELEMETRY_REPLY_MS+2U) return;

    if (settle.active && active.drive.distance_mm) {
        if (now-settle.since < 25U || settle.samples >= STOP_ALL_SAMPLES) return;
        id = axis_id[settle.samples % WHEEL_COUNT];
        code = settle.samples < STOP_SPEED_SAMPLES ? ZDT_SPEED : ZDT_POSITION;
    } else if (Axes_Monitor() && telemetry_slot>=2U*WHEEL_COUNT) {
        id=axis_id[telemetry_slot-2U*WHEEL_COUNT];
        code=ZDT_PHASE_MA;
    } else if (active.drive.distance_mm || active.drive.waypoint || active.drive.travel.yaw_limit) {
        id = axis_id[telemetry_slot % WHEEL_COUNT];
        code = ZDT_POSITION;
    } else {
        id = axis_id[telemetry_slot / 2U];
        code = telemetry_slot % 2U ? ZDT_POSITION : ZDT_SPEED;
    }
    if (zdt_begin(&reader,id,code,now,TELEMETRY_REPLY_MS,tx) && transmit(tx,sizeof(tx),now)) {
        uint8_t limit = (active.drive.distance_mm || active.drive.waypoint || active.drive.travel.yaw_limit)
                      ? WHEEL_COUNT : (uint8_t)(2U * WHEEL_COUNT);
        if (Axes_Monitor()) limit=3U*WHEEL_COUNT;
        telemetry_slot = (uint8_t)((telemetry_slot + 1U) % limit);
        telemetry_last_query = now;
    } else zdt_cancel(&reader);
}

static void spin_start(uint32_t now)
{
    ZdtFrame f;
    if (cursor == 0U) {
        memset(&spin, 0, sizeof(spin));
        config_step(now);
        return;
    }
    if (cursor <= sizeof(spin_checks)) {
        read_start(active.id, spin_checks[cursor-1U], now);
        return;
    }
    /* A single finite command also bounds travel if the motor link fails. */
    if (!Axes_Position(&f, active.id, active.reverse != 0, active.spin_rpm,
                               100U, (uint32_t)spin.ppr * active.spin_turns, ZDT_RELATIVE_TO_CURRENT) ||
        !transmit(f.data, f.length, now)) {
        event(MOTOR_JOG_TX, NULL);
        finish();
        return;
    }
    sent = true;
    sent_ms = spin.progress_ms = spin.last_query = now;
    spin.limit_ms = 60000U * active.spin_turns / active.spin_rpm + 3000U;
    spin.last = signed_reply(&spin.origin);
    telemetry_remaining = 0;
    cursor = 0;
    event(MOTOR_SPIN_BEGIN, &spin.origin);
}

/* Only accept repeated stopped-speed / stable-position pairs. A receipt ACK
 * alone is never a sample. Keep the actual delta, even on short travel. */
static void spin_poll(uint32_t now)
{
    uint8_t tx[3];
    const ZdtReply *r = &reader.reply;
    zdt_poll(&reader, now);
    if (now - sent_ms > spin.limit_ms || now - spin.progress_ms > 900U ||
        reader.state == ZDT_TIMEOUT || reader.state == ZDT_REJECTED) {
        event(MOTOR_SPIN_FAULT, NULL);
        start_stop();
        return;
    }
    if (reader.state == ZDT_READY) {
        if (Axes_X(r->address) && !zdt_normalize_x(&reader.reply)) {
            event(MOTOR_SPIN_FAULT,NULL); start_stop(); return;
        }
        if (r->command == ZDT_SPEED) {
            spin.stopped = r->magnitude == 0U;
        } else {
            int32_t pos = signed_reply(r);
            int32_t change = (int32_t)((uint32_t)pos - (uint32_t)spin.last);
            int32_t delta = (int32_t)((uint32_t)pos - (uint32_t)signed_reply(&spin.origin));
            int32_t limit = (int32_t)active.spin_turns * 65536 + 16384;
            if (change < -65536 || change > 65536 || delta < -limit || delta > limit ||
                (active.reverse ? delta > 2048 : delta < -2048)) {
                event(MOTOR_SPIN_FAULT, NULL);
                start_stop();
                return;
            }
            if (change < -32 || change > 32) spin.progress_ms = now;
            if (spin.stopped && change >= -64 && change <= 64 && (delta < -2048 || delta > 2048))
                ++spin.quiet;
            else spin.quiet = 0;
            spin.last = pos;
            if (spin.quiet >= 3U) {
                event(MOTOR_SPIN_END, r);
                start_stop();
                return;
            }
        }
        ZdtReply normalized=*r;
    if (Axes_X(r->address) && !zdt_normalize_x(&normalized)) {
        event(MOTOR_ENCODER_LOST,NULL); start_stop(); return;
    }
    r=&normalized;
    event(MOTOR_WHEEL, r);
        zdt_cancel(&reader);
    }
    if (reader.state != ZDT_IDLE || draining || ack_count || now-last_io<4U ||
        now-spin.last_query<25U) return;
    if (!zdt_begin(&reader, active.id, cursor ? ZDT_POSITION : ZDT_SPEED, now, 45U, tx) ||
        !transmit(tx, sizeof(tx), now)) {
        event(MOTOR_SPIN_FAULT, NULL);
        start_stop();
        return;
    }
    cursor ^= 1U;
    spin.last_query = now;
}

static uint32_t refresh_period(const DriveRequest *req)
{
    if (req->pulses) {
        uint32_t period;
        if (req->lock_heading) return 30U;
        if (!req->manual) return 20U;
        period = 2400U / req->position_rpm;
        if (period > MANUAL_MAX_REFRESH_MS) return MANUAL_MAX_REFRESH_MS;
        return period < 30U ? 30U : period;
    }
    if (req->distance_mm || req->telemetry) return 25U;
    return 20U;
}

static MotorEventKind heading_error(HeadingStatus fault)
{
    switch (fault) {
    case HEADING_STALE: return MOTOR_NAV_STALE;
    case HEADING_DEVIATION: return MOTOR_NAV_DEVIATION;
    case TURN_REVERSED: return MOTOR_TURN_REVERSED;
    case TURN_STALLED: return MOTOR_TURN_STALLED;
    case TURN_TIMEOUT: return MOTOR_TURN_TIMEOUT;
    default: return MOTOR_INVALID_FRAME;
    }
}

static bool lease_valid(uint32_t now)
{
    bool valid;
    Runtime_Lock();
    valid = active.job == DRIVE && active.drive.waypoint ? now - track_stamp < WAYPOINT_LEASE_MS :
            now - manual_last_keep < MANUAL_LEASE_MS;
    Runtime_Unlock();
    if (!valid) {
        if (active.job == ARM_JOB) ArmLink_Fail(ARM_LEASE);
        else event(MOTOR_KEEP_TIMEOUT, NULL);
        start_stop();
    }
    return valid;
}

static bool control_step(uint32_t now, bool emit, DriveOutput *output)
{
    const DriveRequest *req = &active.drive;
    DriveCycle cycle = {.now=now};
    cycle.request = *req;
    if (req->waypoint) {
        Runtime_Lock();
        cycle.request.target = track_target;
        Runtime_Unlock();
    }
    cycle.sample = Attitude_Heading();
    if (req->source.mode == LOC_IMU)
        cycle.inertial_valid = Attitude_MoveSample(now,&cycle.inertial_x,&cycle.inertial_y);
    memcpy(cycle.encoder_delta, enc_delta, sizeof(cycle.encoder_delta));
    cycle.start = !sent;
    cycle.stopped_verified = settle.active && settle.samples == STOP_ALL_SAMPLES;
    cycle.emit = emit;
    if (cycle.start) cross_mask = 0;
    if (cycle.stopped_verified) {
        /* All final positions were read after two complete zero-speed scans. */
        cycle.complete_frame = true;
        cycle.aligned = reference_at(now);
    } else if (!settle.active && cross_mask == (1U << WHEEL_COUNT)-1U) {
        cycle.complete_frame = align_wheels(now,cycle.ahead_counts,&cycle.aligned);
    }
    if (cycle.complete_frame) cross_mask = 0;
    if (!Dispatch_Control(&cycle, output)) {
        event(MOTOR_CONTROL_TIMEOUT, NULL);
        start_stop();
        return false;
    }
    memset(enc_delta, 0, sizeof(enc_delta));
    if (output->status == DRIVE_NEED_IMU) {
        event(req->lock_heading ? MOTOR_NAV_NEED : MOTOR_HOLD_NEED, NULL);
        finish();
        return false;
    }
    Runtime_Lock();
    navigation.report = output->report;
    if (req->distance_mm && (output->status == DRIVE_OK || output->status == DRIVE_DONE ||
        output->status == DRIVE_STOP_TIMEOUT || output->status == DRIVE_POSE_LOST)) {
        /* 航向或 IMU 故障时 report 可能只含角度。保留最近一次有效位置。 */
        navigation.selected_along_mm = output->report.delta_md;
        navigation.selected_cross_mm = output->report.cross_mm;
        navigation.distance_along_mm = output->report.wheel_delta_mm;
        navigation.distance_cross_mm = output->report.wheel_cross_mm;
        navigation.distance_reverse = req->target.x < 0.0f || req->target.y < 0.0f;
        navigation.distance_valid = true;
    }
    navigation.line_xy = req->line_xy;
    navigation.lateral = req->target.y != 0;
    navigation.source = req->source;
    if (req->distance_mm) navigation.mode = NAV_MOVE;
    else if (req->lock_heading) navigation.mode = req->turn_deg ? NAV_TURN : NAV_LOCK;
    Runtime_Unlock();
    switch (output->status) {
    case DRIVE_OK: return true;
    case DRIVE_DONE: event(req->distance_mm ? MOTOR_MOVE_DONE : MOTOR_TURN_DONE, NULL); break;
    case DRIVE_FAULT: event(heading_error(output->fault), NULL); break;
    case DRIVE_XY_INVALID: event(MOTOR_XY_INVALID,NULL); break;
    case DRIVE_XY_DISAGREE: event(MOTOR_XY_DISAGREE,NULL); break;
    case DRIVE_XY_LIMIT: event(MOTOR_XY_LIMIT,NULL); break;
    case DRIVE_STOP_TIMEOUT: event(MOTOR_STOP_TIMEOUT,NULL); break;
    case DRIVE_POSE_LOST: event(MOTOR_POSE_LOST,NULL); break;
    default: event(MOTOR_INVALID_FRAME, NULL); break;
    }
    start_stop();
    return false;
}

static void drive_step(uint32_t now)
{
    const DriveRequest *req = &active.drive;
    unsigned count = (req->distance_mm || req->waypoint || req->line_xy || req->travel.yaw_limit)
                   ? 4U : (req->pulses ? 2U : 3U);
    /* 停车期间让出总线给速度与位置回读，同时定期重发停车批次。 */
    uint32_t period = settle.active ? 120U : refresh_period(req);
    uint32_t elapsed = now - last_frame;
    DriveOutput output;
    ZdtBatch batch;

    if (!sent && cursor < WHEEL_COUNT * count) {
        read_start(axis_id[cursor/count], checks[cursor%count], now);
        return;
    }
    if (sent) {
        unsigned w;
        if (!settle.active && (req->travel.yaw_limit || req->waypoint || req->line_xy)) {
            uint32_t enc_limit = bus_tolerant ? 550U : 280U;
            uint32_t prog_limit = bus_tolerant ? 1400U : 850U;
            if (req->line_xy && !req->distance_mm) enc_limit = 350U;
            for (w = 0; w < WHEEL_COUNT; ++w) {
                if (now - encoder_at[w] > enc_limit ||
                    (!req->waypoint && now - progress_at[w] > prog_limit)) {
                    event(MOTOR_ENCODER_LOST, NULL);
                    start_stop();
                    return;
                }
            }
        }
        if (!req->manual && now - sent_ms >= (req->pulses ? BENCH_POSITION_TIMEOUT_MS : 600U)) {
            start_stop();
            return;
        }
        if (req->pulses && !req->manual) return;
        if (elapsed < period) {
            if (req->telemetry && control_step(now, false, &output))
                telemetry_step(now, period - elapsed);
            return;
        }
        if (req->telemetry) {
            if (reader.state == ZDT_READY) record_telemetry(&reader.reply, now);
            if (active.job != DRIVE) return;
            zdt_cancel(&reader);
        }
    }
    if (!control_step(now, true, &output)) return;
    /* A higher-priority wakeup or the control handoff may cross a deadline.
     * Never extend a manual lease by sending a final position segment. */
    now = Board_Millis();
    if (req->manual && !lease_valid(now)) return;
    if (sent && !req->manual && now - sent_ms >= 600U) {
        start_stop();
        return;
    }
    if (sent && (draining || now - last_frame > 2U * period)) {
        event(MOTOR_LATE, NULL);
        start_stop();
        return;
    }
    if (!sent && req->distance_mm && req->source.mode!=LOC_IMU &&
        req->source.mount && !req->travel.yaw_limit) {
        Attitude_BeginObservedXY();
        Runtime_Lock();
        navigation.observer_mount = req->source.mount;
        navigation.observer_status = NULL;
        Runtime_Unlock();
    }
    if (!Axes_Pack(axis_id, output.axes, &batch) || !transmit(batch.data, batch.length, now)) {
        event(MOTOR_INVALID_FRAME, NULL);
        start_stop();
        return;
    }
    if (req->distance_mm && !settle.active && output.axes[0].mode == AX_STOP) {
        settle.active = true;
        settle.since = now;
        settle.samples = 0;
    }
    if (req->travel.pose_control || (req->travel.yaw_limit && !req->distance_mm)) {
        /* 合成平移时个别轮可以合法静止；定角转向进入稳态区时四轮目标为 0。 */
        for (unsigned w=0; w<WHEEL_COUNT; ++w)
            if (!output.axes[w].target) progress_at[w] = now;
    }
    if (!sent) {
        unsigned w;
        for (w = 0; w < WHEEL_COUNT; ++w) encoder_at[w] = progress_at[w] = now;
        sent_ms = now;
        sent = true;
        telemetry_slot = telemetry_remaining = 0U;
        telemetry_last_query = now - TELEMETRY_POLL_MS;
        event(req->manual ? MOTOR_MANUAL_ACTIVE : MOTOR_DRIVE_QUEUED, NULL);
    }
    last_frame = now;
}

static void arm_failed(ArmError error)
{
    ArmLink_Fail(error);
    if (ArmLink_InMotion()) start_stop();
    else {
        event(MOTOR_ARM, NULL);
        finish();
    }
}

static void arm_poll(uint32_t now)
{
    ZdtFrame f;
    bool writable = !draining && (!guarded || now - last_io >= 5U);
    if (Arm_IsMotion(&active.arm) && !lease_valid(Board_Millis())) return;
    switch (ArmLink_Poll(now, writable, &f)) {
    case LINK_WRITE:
        if (!transmit(f.data, f.length, now)) arm_failed(ARM_TX);
        break;
    case LINK_PROGRESS: event(MOTOR_ARM, NULL); break;
    case LINK_COMPLETE:
        event(MOTOR_ARM, NULL);
        finish();
        break;
    case LINK_FAILED: arm_failed(ArmLink_Report()->error); break;
    case LINK_WAIT: break;
    }
}

void MotorBus_Poll(uint32_t now)
{
    uint8_t b;
    unsigned budget = 256;
    ZdtFrame f;
    bool stopping, new_arm = false;
    Runtime_Lock();
    stopping = stop_request;
    stop_request = false;
    if (stopping) occupied = true;
    else if (pending.job != IDLE) {
        memset(&working, 0, sizeof(working));
        active = pending;
        memset(&settle,0,sizeof(settle));
        memset(&stationary,0,sizeof(stationary));
        new_arm = active.job == ARM_JOB;
        pending.job = IDLE;
        cursor = 0;
        sent = false;
        ack_count = 0;
    }
    Runtime_Unlock();
    if (new_arm) {
        ArmLink_Begin(&active.arm, active.at);
        if (active.arm.action == ARM_CLEAR) {
            arm_poll(now); /* RAM only, even with the motor UART disabled. */
            return;
        }
    }
    if (stopping) {
        if (active.job == IDLE) memset(&working, 0, sizeof(working));
        working.ok = false;
        if (active.job != STOPPING) start_stop();
    }
    if (active.job == IDLE && !opened) return;
    if (tx_fault && active.job != IDLE && active.job != STOPPING) {
        if (active.job == ARM_JOB) arm_failed(ARM_TX);
        else {
            event(MOTOR_TX_LATCHED,NULL);
            finish();
        }
    }
    if (!opened) {
        if (active.job == IDLE) return;
        if (!Serial_Open(PORT_MOTOR,ZDT_BAUD)) {
            if (active.job == ARM_JOB) arm_failed(ARM_TX);
            else {
                event(MOTOR_PORT,NULL);
                finish();
            }
            return;
        }
        opened = true;
    }
    if (draining && Serial_TxIdle(PORT_MOTOR)) {
        draining = false;
        last_io = last_tc = now;
    } else if (draining && !tx_fault && now-tx_start>=25U) {
        tx_fault = true;
        event(MOTOR_TX_STALLED,NULL);
        if (active.job == ARM_JOB) ArmLink_Fail(ARM_TX);
        start_stop();
    }
    if (Serial_RxFault(PORT_MOTOR)) {
        event(MOTOR_UART,NULL);
        last_io = now;
        guarded = true;
        if (active.job == ARM_JOB) arm_failed(ARM_UART);
        else if (active.job != STOPPING) {
            if (sent && active.job != IDLE) start_stop();
            else if (active.job != IDLE) finish();
        }
    }
    if (active.job == DRIVE && active.drive.waypoint && track_stop) {
        /* 只由已明确收到的停车/到点请求进入；停稳和末位置还要读回。 */
        working.ok = true;
        working.reason = MOTOR_STOPPED;
        working.track_sent = sent;
        start_stop();
    }
    if (active.job == SPIN || (active.job == DRIVE && active.drive.manual)) (void)lease_valid(now);
    while (budget-- && Serial_Read(PORT_MOTOR,&b)) {
        last_io = now;
        guarded = true;
        if (active.job == ARM_JOB) ArmLink_Feed(b, now);
        else if (sent) {
            if (!motor_reply(b,now)) {
                event(MOTOR_BAD_REPLY,NULL);
                start_stop();
            }
        } else if (cfg_wait) {
            if (cfg_used<sizeof(cfg_data)) cfg_data[cfg_used++] = b;
        } else zdt_feed(&reader,b,now);
    }
    if (active.job == IDLE) return;
    if (active.job == ARM_JOB) {
        arm_poll(now);
        return;
    }
    if (sent && ack_count && now-ack_ms>=10U) {
        event(MOTOR_SHORT_REPLY,NULL);
        start_stop();
    }
    if (active.job == STOPPING) {
        if (tx_fault && draining && now - tx_start >= 200U) {
            draining = false;
            working.ok = false;
            finish();
            return;
        }
        if (draining || now-last_tc < 3U) return;
        if (cursor == stop_count) {
            event(stop_count == AXIS_COUNT ? MOTOR_ALL_STOPPED : MOTOR_STOPPED,NULL);
            finish();
        } else if (stop_batch) {
            ZdtFrame frames[WHEEL_COUNT];
            ZdtBatch batch;
            unsigned i;
            for (i = 0U; i < stop_count; ++i)
                if (!zdt_pack_stop(&frames[i], stop_ids[i])) break;
            if (i != stop_count || !zdt_pack_emm_batch(&batch, frames, stop_count))
                stop_batch = false;
            else if (transmit(batch.data, batch.length, now))
                cursor = stop_count;
        } else if (zdt_pack_stop(&f,stop_ids[cursor]) && transmit(f.data,f.length,now))
            ++cursor;
        return;
    }
    if (sent) {
        if (active.job == DRIVE) drive_step(now);
        else if (active.job == SPIN) spin_poll(now);
        else if (now-sent_ms >= BENCH_POSITION_TIMEOUT_MS) start_stop();
        return;
    }
    if (now-active.at > 1000U) {
        event(MOTOR_EXPIRED,NULL);
        finish();
        return;
    }
    if (cfg_wait) { config_step(now); return; }
    zdt_poll(&reader,now);
    if (reader.state == ZDT_WAITING) return;
    if (reader.state != ZDT_IDLE) { read_done(now); return; }
    if (draining || (guarded && now-last_io < 5U)) {
        if (active.job == QUERY && !cursor) { event(MOTOR_BUSY,NULL); finish(); }
        return;
    }
    if (verify_x) config_step(now);
    else if (active.job == QUERY) {
        bool units=active.id<=7U && (active.code==ZDT_SPEED || active.code==ZDT_POSITION);
        read_start(active.id,units && !cursor ? ZDT_OPTIONS : active.code,now);
    }
    else if (active.job == CONFIG) config_step(now);
    else if (active.job == SPIN) spin_start(now);
    else if (active.job == DRIVE) drive_step(now);
    else if (active.job == STILL) {
        if (now-stationary.wait_since < stationary.wait_ms) return;
        if (stationary.read_position)
            read_start(axis_id[cursor/2U], ZDT_POSITION, now);
        else if (cursor >= 2U*WHEEL_COUNT)
            read_start(axis_id[cursor - 2U*WHEEL_COUNT], ZDT_POSITION, now);
        else read_start(axis_id[cursor/2U], stationary_checks[cursor%2U], now);
    }
    else if (active.job == CHECK)
        read_start(axis_id[cursor/3U],checks[cursor%3U],now);
    else if (active.job == JOG) {
        if (cursor < 2U) read_start(active.id,checks[cursor],now);
        else if (Axes_Position(&f,active.id,active.reverse != 0,
                                       10,100,active.jog_pulses,ZDT_RELATIVE_TO_CURRENT) &&
                 transmit(f.data,f.length,now)) {
            sent = true;
            sent_ms = now;
            event(MOTOR_JOG_QUEUED,NULL);
        } else { event(MOTOR_JOG_TX,NULL); finish(); }
    }
}
