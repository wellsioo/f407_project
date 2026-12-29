#include "arm_link.h"
#include "race_config.h"
#include "axis_pack.h"
#include "robot_config.h"
#include <string.h>

/* One outstanding request across all seven drivers. No command retries.
 * Use pollable 3C/35/36 after the FD receipt, even for very short jogs. */
typedef enum { OPTIONS, SETTINGS, FLAGS, SPEED, CURRENT_MA, ABSOLUTE, POSITION, MOVE, RECEIPT } Phase;
static ArmTeaching history[AXIS_COUNT - WHEEL_COUNT];
static struct {
    ArmRequest request;
    ArmReport report;
    ArmTeaching *teach;
    ArmMove move;
    Phase phase;
    int32_t pos[ARM_AXES];
    uint8_t probe_mask, query_id;
    ZdtBus reader;
    uint32_t start, tx_ms, motion_ms, report_ms, position_ms;
    bool waiting, moving, acknowledged, confirming, retrying;
    bool position_seen, keep_on_position_fault;
    bool approach, correcting;
    uint8_t stopped_samples;
    int32_t stopped_position;
    uint8_t raw[38], used, retries_left;
} job;

void ArmLink_References(const ArmTeaching *points)
{
    if (points) memcpy(history, points, sizeof(history));
    else memset(history, 0, sizeof(history));
}

/* 同一个总线请求内先采集关联轴，最后读执行轴，途中不允许插入其它动作。 */
static void select_axis(void)
{
    job.query_id = job.request.id;
    for (unsigned axis = 0; axis < ARM_AXES; ++axis) {
        if (job.probe_mask & (1U << axis)) {
            job.query_id = (uint8_t)(5U + axis);
            break;
        }
    }
    job.teach = NULL;
    for (unsigned i = WHEEL_COUNT; i < AXIS_COUNT; ++i)
        if (axis_id[i] == job.query_id) job.teach = &history[i-WHEEL_COUNT];
    job.phase = OPTIONS;
    memset(&job.report.sample,0,sizeof(job.report.sample));
}

void ArmLink_Begin(const ArmRequest *r, uint32_t now)
{
    memset(&job, 0, sizeof(job));
    job.request = *r;
    job.report.action = r->action;
    job.report.id = r->id;
    job.start = now;
    job.retries_left = r->read_retries;
    if (r->manual && !r->manual->road_mode) {
        unsigned axis = r->id - 5U;
        job.probe_mask = (uint8_t)(7U & ~(1U << axis));
        /* 有升降参考即可向上脱离，不要求其它轴也已认标。 */
        if (axis == ARM_LIFT && (r->action == ARM_JOG || r->action == ARM_RUN) &&
            r->pulses * r->manual->lift_sign > 0) job.probe_mask = 0;
    }
    select_axis();
}

bool ArmLink_InMotion(void) { return job.moving; }
const ArmReport *ArmLink_Report(void) { return &job.report; }

void ArmLink_Fail(ArmError error)
{
    job.report.error = error;
    job.report.moving = false;
    /* 急停或过载只取消动作。下一次静止读数刷新位置，不清除零点。 */
    if (Axes_Road() && job.teach && job.teach->valid &&
        (error==ARM_CANCELED || error==ARM_OVERLOAD)) {
        job.teach->settle=true;
        job.teach->settle_bounded=false;
        return;
    }
    if (job.teach && job.teach->valid && job.moving && job.acknowledged &&
        (error == ARM_OVERSHOOT || error == ARM_CANCELED ||
         (job.keep_on_position_fault && (error == ARM_STALLED || error == ARM_TIMEOUT ||
                                         error == ARM_LIMIT))) &&
        Arm_Health(&job.report.sample) == ARM_OK) {
        int32_t pos = job.report.sample.position;
        /* 已确认的定位可在最后回读与原目标之间制动。越目标后只容许正常漂移。 */
        Arm_ExpectStoppedReference(job.teach, pos, error == ARM_CANCELED ? job.move.commanded : pos);
        return;
    }
    if (job.teach && (error == ARM_BRAKE ||
        (error == ARM_LIMIT && Arm_Health(&job.report.sample) == ARM_LIMIT))) {
        if (job.moving && job.teach->valid) job.teach->settle = true;
        return;
    }
    if (job.teach && (job.moving || error == ARM_OFFLINE || error == ARM_UART ||
                      error == ARM_CONFIG || error == ARM_MODE || error == ARM_PROTOCOL))
        job.teach->valid = 0;
}

void ArmLink_EndRun(void)
{
    job.report.error = ARM_OK;
    job.report.moving = false;
    job.moving = false;
    if (job.teach && job.teach->valid) job.teach->settle = true;
}

static ArmLinkStep fail(ArmError error)
{
    ArmLink_Fail(error);
    return LINK_FAILED;
}

static ArmLinkStep position_fault(ArmError error, uint32_t now)
{
    const ArmSample *s = &job.report.sample;
    int64_t position = s->position;
    bool in_range = position>=job.move.lower && position<=job.move.upper;
    /* 软件限位仍立即停车。仅在边界附近的完整健康回读上保留坐标。 */
    bool near_limit = Axes_Road() && error==ARM_LIMIT && !in_range &&
        position>=(int64_t)job.move.lower-ARM_REFERENCE_DRIFT_COUNTS &&
        position<=(int64_t)job.move.upper+ARM_REFERENCE_DRIFT_COUNTS;
    job.keep_on_position_fault = job.position_seen && now-job.position_ms<=120U &&
        job.move.bounded && (in_range || near_limit);
    if (job.keep_on_position_fault && job.report.has_limits && Arm_Health(s)==ARM_OK)
        Arm_Describe(job.teach,&job.report);
    return fail(error);
}

void ArmLink_Feed(uint8_t byte, uint32_t now)
{
    if (!job.waiting) {
        /* Discard a previous job's trailing bytes before the first query or
         * late bytes from a timed-out read query that is about to be retried. */
        if (job.phase != OPTIONS && !job.retrying) ArmLink_Fail(ARM_PROTOCOL);
    } else if (job.phase == SETTINGS || job.phase == RECEIPT) {
        if (job.used == sizeof(job.raw)) ArmLink_Fail(ARM_PROTOCOL);
        else job.raw[job.used++] = byte;
    } else zdt_feed(&job.reader, byte, now);
}

static ArmLinkStep publish(bool moving, uint32_t now)
{
    job.report.moving = moving;
    job.report_ms = now;
    Arm_Describe(job.teach, &job.report);
    return moving ? LINK_PROGRESS : LINK_COMPLETE;
}

static ArmError check_manual(const ArmSample *s)
{
    ArmRequest *r = &job.request;
    const RaceConfig *c = r->manual;
    unsigned axis = r->id - 5U;
    ArmReport *out = &job.report;
    Arm_Describe(job.teach, out);
    if (!(out->valid & 1U)) return ARM_UNREFERENCED;
    if (s->ppr != r->expected_ppr) return ARM_CONFIG;
    int32_t here = out->relative;
    int32_t goal = r->target;
    if (r->action == ARM_GOTO) {
        if (!(out->valid & (1U << r->point))) return ARM_UNMARKED;
        goal = r->point == 1 ? out->a : r->point == 2 ? out->b : 0;
    } else if (r->action == ARM_RUN) goal = r->pulses > 0 ? r->upper : r->lower;
    else if (r->action == ARM_JOG) goal = here + r->pulses;
    out->has_limits = true;
    out->lo = r->lower;
    out->hi = r->upper;
    out->target = goal;
    job.pos[axis] = here;
    if (goal < r->lower || goal > r->upper) return ARM_RANGE;
    if (c->road_mode) return ARM_OK; /* 共用整轴行程，取消工位限深与局部降速。 */
    if (r->station_jog && (r->pulses*c->lift_sign>=0 ||
        !RaceConfig_StationJog(c,job.pos[ARM_ROTATE],job.pos[ARM_REACH]))) {
        int32_t floor=RaceConfig_LiftFloor(c,job.pos[ARM_ROTATE],job.pos[ARM_REACH]);
        if (c->lift_sign>0) out->lo=floor; else out->hi=floor;
        return ARM_COLLISION;
    }
    if (axis == ARM_LIFT && !r->station_jog && (goal - here) * c->lift_sign < 0) {
        int32_t floor = RaceConfig_LiftFloor(c,job.pos[ARM_ROTATE],job.pos[ARM_REACH]);
        if (c->lift_sign > 0) out->lo = floor;
        else out->hi = floor;
        if ((here - floor) * c->lift_sign <= 0 ||
            (r->action != ARM_RUN && (goal - floor) * c->lift_sign < 0)) return ARM_COLLISION;
        /* 按住运动也必须对动态下限提前刹车。 */
        r->lower = out->lo;
        r->upper = out->hi;
        if (r->action == ARM_RUN) goal = out->target = floor;
    }
    if (axis != ARM_LIFT && (c->safe_lift - job.pos[ARM_LIFT])*c->lift_sign > c->start_tolerance) {
        if (r->action != ARM_JOG || r->pulses < -32 || r->pulses > 32) return ARM_LOW_LIFT;
        /* 小步也不能越过车内边界。检查整个步长，防止多次微调穿过禁区。 */
        for (int32_t x = here; ; x += goal > here ? 1 : -1) {
            job.pos[axis] = x;
            int32_t floor = RaceConfig_LiftFloor(c,job.pos[ARM_ROTATE],job.pos[ARM_REACH]);
            if ((job.pos[ARM_LIFT] - floor)*c->lift_sign < 0) return ARM_COLLISION;
            if (x == goal) break;
        }
        r->rpm = ARM_MIN_RPM;
    }
    int32_t remaining = goal > here ? r->upper - here : here - r->lower;
    if (r->action == ARM_RUN && remaining <= (int32_t)(r->rpm * s->ppr * r->guard_ms / 60000U) + 64)
        r->rpm = ARM_MIN_RPM;
    return ARM_OK;
}

static ArmLinkStep evaluate(uint32_t now)
{
    ArmSample *s = &job.report.sample;
    ArmError error;
    bool done;
    if (!job.moving) {
        if (job.request.manual && !job.confirming) {
            ArmRequest read = {.action = ARM_READ};
            error = Arm_Prepare(&read,s,job.teach,&job.move);
            if (error != ARM_OK) return fail(error);
            error = Arm_Health(s);
            if (error != ARM_OK) return fail(error);
            if (s->rpm) return fail(ARM_MOVING);
            if (job.probe_mask) {
                unsigned axis = job.query_id - 5U;
                ArmReport probe = {.sample = *s};
                if (s->ppr != (uint32_t)job.request.manual->axis[axis].ppr) return fail(ARM_CONFIG);
                Arm_Describe(job.teach,&probe);
                if (!(probe.valid & 1U)) return fail(ARM_UNREFERENCED);
                if (!RaceConfig_InRange(job.request.manual,(ArmAxis)axis,probe.relative)) return fail(ARM_RANGE);
                job.pos[axis] = probe.relative;
                job.probe_mask &= ~(1U << axis);
                select_axis();
                return LINK_WAIT;
            }
            error = check_manual(s);
            if (error != ARM_OK) return fail(error);
        }
        error = Arm_Prepare(&job.request, s, job.teach, &job.move);
        if (error != ARM_OK) return fail(error);
        if (job.request.preview) return publish(false, now);
        if (job.correcting && (!(s->flags & 2U) || (job.move.pulses &&
            (!job.move.trim || s->position!=job.stopped_position)))) return fail(ARM_CHANGED);
        /* 长行程先停在目标同侧，实读后重算末段。点动、连续和补位不分段。 */
        uint16_t slow=Axes_Road() ? 0 : Axes_FinishRpm(job.query_id);
        if (slow && slow<ARM_MIN_RPM) slow=ARM_MIN_RPM;
        if (slow && slow<job.request.rpm && job.request.action==ARM_TARGET &&
            !job.approach && job.move.pulses) {
            int32_t tail=(int32_t)s->ppr/50; /* 0.02 圈 */
            int32_t travel=job.move.pulses;
            ArmRequest leg=job.request;
            if (travel>tail*2 || travel< -tail*2) {
                leg.target+=travel>0 ? -tail : tail;
                job.approach=true;
            } else leg.rpm=job.request.rpm=slow;
            error=Arm_Prepare(&leg,s,job.teach,&job.move);
            if (error!=ARM_OK) return fail(error);
        }
        if (!job.move.pulses) {
            /* At the requested point already. Confirm it on a second
             * stationary sample without sending a zero-length FD. */
            if ((job.request.action != ARM_GOTO && job.request.action != ARM_TARGET) || job.confirming)
                return publish(false, now);
            job.confirming = true;
            job.phase = FLAGS;
            return LINK_WAIT;
        }
        if (job.confirming) return fail(ARM_MOVING);
        job.phase = MOVE;
    } else if (job.request.action == ARM_RUN) {
        error = Arm_Health(s);
        if (error != ARM_OK) return fail(error);
        error = Arm_CheckRun(&job.request, &job.move, s);
        if (error != ARM_OK) return fail(error);
        if (job.teach->valid) job.teach->last = s->position;
        job.phase = FLAGS;
        if (now - job.report_ms >= 100U) return publish(true, now);
    } else {
        job.position_seen = true;
        job.position_ms = now;
        error = Arm_Observe(&job.move, s, now - job.motion_ms, &done);
        if (error != ARM_OK) return position_fault(error, now);
        if (!done && !job.correcting && Arm_TrimReady(&job.request,&job.move,s,job.teach)) {
            /* 三次相同位置，排除 RPM 已显示 0 但编码仍在变化的收敛过程。 */
            if (!job.stopped_samples || job.stopped_position!=s->position) {
                job.stopped_position=s->position;
                job.stopped_samples=1;
            } else if (++job.stopped_samples>=3U) {
                job.teach->last=s->position;
                job.correcting=true;
                job.moving=job.acknowledged=job.position_seen=false;
                job.start=now;
                select_axis();
                return LINK_WAIT;
            }
        } else job.stopped_samples=0;
        if (done) {
            job.teach->last = s->position;
            job.moving = false;
            if (job.approach) {
                job.approach=false;
                job.acknowledged=job.position_seen=false;
                job.request.rpm=Axes_FinishRpm(job.query_id);
                if (job.request.rpm<ARM_MIN_RPM) job.request.rpm=ARM_MIN_RPM;
                /* 两段之间重新检查，不把第一段到位当最终成功。 */
                if (job.request.manual) {
                    job.probe_mask=(uint8_t)(7U & ~(1U<<(job.request.id-5U)));
                    job.start=now;
                    select_axis();
                    return LINK_WAIT;
                }
                job.start=now;
                job.phase=FLAGS;
                return publish(true,now);
            }
            return publish(false, now);
        }
        job.phase = FLAGS;
        if (now - job.report_ms >= 100U) return publish(true, now);
    }
    return LINK_WAIT;
}

static bool retry_read_query(void)
{
    if (job.phase == MOVE || job.phase == RECEIPT || !job.retries_left) return false;
    --job.retries_left;
    zdt_cancel(&job.reader);
    job.waiting = false;
    job.retrying = true;
    job.used = 0;
    return true;
}

static ArmLinkStep receive(uint32_t now)
{
    ArmSample *s = &job.report.sample;
    const ZdtReply *r = &job.reader.reply;
    if (now - job.tx_ms >= 60U) {
        if (retry_read_query()) return LINK_WAIT;
        return fail(job.phase == RECEIPT ? ARM_ACK : ARM_OFFLINE);
    }
    if (job.phase == SETTINGS) {
        ZdtEmmConfig cfg;
        if (job.used < 33U) return LINK_WAIT;
        if (job.raw[0] != job.query_id || !zdt_parse_emm_config(job.raw,job.used,&cfg)) {
            if (retry_read_query()) return LINK_WAIT;
            return fail(ARM_CONFIG);
        }
        if (job.raw[5] > 5U ||
            job.raw[4] != ((s->options & 1U) ? 0x32U : 0x19U)) return fail(ARM_CONFIG);
        s->microsteps = cfg.microsteps;
        s->ppr = ((s->options & 1U) ? 400U : 200U) * s->microsteps;
        s->response = cfg.response;
        s->pulse_mode = job.raw[5];
        job.retries_left = job.request.read_retries;
        job.phase = FLAGS;
    } else if (job.phase == RECEIPT) {
        uint8_t cmd = job.request.action == ARM_RUN ? 0xF6U : 0xFDU;
        if (job.used < 4U) return LINK_WAIT;
        if (job.used != 4U || job.raw[0] != job.request.id || job.raw[1] != cmd ||
            job.raw[2] != 2U || job.raw[3] != 0x6BU) return fail(ARM_ACK);
        job.waiting = false;
        job.retries_left = job.request.read_retries;
        job.acknowledged = true;
        job.phase = FLAGS;
        return publish(true, now);
    } else {
        zdt_poll(&job.reader, now);
        if (job.reader.state == ZDT_WAITING) return LINK_WAIT;
        if (job.reader.state == ZDT_TIMEOUT) {
            if (retry_read_query()) return LINK_WAIT;
            return fail(ARM_OFFLINE);
        }
        if (job.reader.state != ZDT_READY) {
            if (retry_read_query()) return LINK_WAIT;
            return fail(ARM_PROTOCOL);
        }
        job.waiting = false;
        job.retries_left = job.request.read_retries;
        switch (job.phase) {
        case OPTIONS:
            s->options = (uint16_t)r->magnitude;
            if (!Axes_Match(job.query_id,s->options)) return fail(ARM_MODE);
            job.phase = SETTINGS;
            break;
        case FLAGS:
            s->flags = (uint16_t)r->magnitude;
            if (job.moving) {
                ArmError status = Arm_Health(s);
                if (status != ARM_OK) return fail(status);
            }
            job.phase = SPEED;
            break;
        case SPEED:
            if (r->magnitude > 5000U) return fail(ARM_PROTOCOL);
            s->rpm = (int16_t)(r->negative ? -(int32_t)r->magnitude : (int32_t)r->magnitude);
            job.phase = Axes_Monitor() ? CURRENT_MA :
                ((Axes_Road() && job.query_id==5) || job.request.read_absolute ? ABSOLUTE : POSITION);
            break;
        case CURRENT_MA:
            job.report.phase_ma=(uint16_t)r->magnitude;
            if (Arm_IsMotion(&job.request) && Axes_Overload(job.query_id,r->magnitude))
                return fail(ARM_OVERLOAD);
            job.phase=(job.query_id==5 || job.request.read_absolute) ? ABSOLUTE : POSITION;
            break;
        case ABSOLUTE:
            job.report.absolute=(uint16_t)r->magnitude;
            job.report.has_absolute=true;
            job.phase = POSITION;
            break;
        case POSITION:
            if (r->magnitude > INT32_MAX) return fail(ARM_RANGE);
            s->position = r->negative ? -(int32_t)r->magnitude : (int32_t)r->magnitude;
            return evaluate(now);
        default: return fail(ARM_PROTOCOL);
        }
    }
    job.waiting = false;
    return LINK_WAIT;
}

ArmLinkStep ArmLink_Poll(uint32_t now, bool writable, ZdtFrame *frame)
{
    static const uint8_t codes[] = {ZDT_OPTIONS, 0x42U, ZDT_BOTH_FLAGS, ZDT_SPEED, ZDT_PHASE_MA, ZDT_ENCODER, ZDT_POSITION};
    uint8_t id = job.query_id;
    if (!job.teach) return fail(ARM_ARGS);
    if (job.request.action == ARM_CLEAR) {
        memset(job.teach, 0, sizeof(*job.teach));
        return publish(false, now);
    }
    if (job.report.error != ARM_OK) return LINK_FAILED;
    if (job.moving ? now - job.motion_ms >= job.move.timeout_ms : now - job.start >= 650U)
        return position_fault(ARM_TIMEOUT, now);
    if (job.waiting) return receive(now);
    if (!writable) return LINK_WAIT;

    job.tx_ms = now;
    job.used = 0;
    job.waiting = true;
    job.retrying = false;
    if (job.phase == MOVE) {
        if (job.request.action == ARM_RUN) {
            if (!zdt_pack_emm_speed(frame,id,job.request.pulses<0,job.request.rpm,job.move.emm_accel))
                return fail(ARM_SPEED);
        } else {
            int32_t p = job.move.pulses;
            uint32_t count=(uint32_t)(p<0 ? -p : p);
            if (!zdt_pack_emm_position(frame,id,p<0,job.request.rpm,job.move.emm_accel,
                                       count,ZDT_RELATIVE_TO_CURRENT))
                return fail(ARM_RANGE);
        }
        job.moving = true;
        job.motion_ms = now;
        job.phase = RECEIPT;
    } else if (job.phase == SETTINGS) {
        frame->length = 4U;
        frame->data[0] = id;
        frame->data[1] = 0x42U;
        frame->data[2] = 0x6CU;
        frame->data[3] = 0x6BU;
    } else {
        if (job.phase > POSITION ||
            !zdt_begin(&job.reader, id, codes[job.phase], now, 50U, frame->data))
            return fail(ARM_PROTOCOL);
        frame->length = 3U;
    }
    return LINK_WRITE;
}
