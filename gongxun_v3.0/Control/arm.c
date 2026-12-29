#include "arm.h"
#include "race_config.h"
#include "robot_config.h"
#include <string.h>

#define COUNTS_PER_TURN 65536L
#define SETTLED_COUNTS 146U  /* 0.8 degrees at the motor */

static uint32_t distance(int32_t a, int32_t b)
{
    return a >= b ? (uint32_t)a - (uint32_t)b : (uint32_t)b - (uint32_t)a;
}

void Arm_ExpectStoppedReference(ArmTeaching *t, int32_t current, int32_t endpoint)
{
    t->settle = t->settle_bounded = true;
    t->settle_lo = current < endpoint ? current : endpoint;
    t->settle_hi = current > endpoint ? current : endpoint;
}

static bool unexpected_position(const ArmTeaching *t, int32_t pos)
{
    if (!t->settle) return distance(pos, t->last) > ARM_REFERENCE_DRIFT_COUNTS;
    if (!t->settle_bounded) return false;
    return (pos < t->settle_lo && distance(pos, t->settle_lo) > ARM_REFERENCE_DRIFT_COUNTS) ||
           (pos > t->settle_hi && distance(pos, t->settle_hi) > ARM_REFERENCE_DRIFT_COUNTS);
}

/* Round symmetrically without overflowing near a signed multi-turn boundary. */
static int32_t as_pulses(int32_t position, int32_t origin, uint32_t ppr)
{
    int64_t x = ((int64_t)position - origin) * ppr;
    return (int32_t)((x + (x < 0 ? -32768L : 32768L)) / COUNTS_PER_TURN);
}

bool Arm_IsMotion(const ArmRequest *r)
{
    return r->action == ARM_TARGET || r->action == ARM_GOTO || r->action == ARM_JOG || r->action == ARM_RUN;
}

static bool road_request(const ArmRequest *r)
{
    return r->manual && r->manual->road_mode;
}

bool Arm_Valid(const ArmRequest *r)
{
    if (!r || (unsigned)r->action > ARM_TARGET) return false;
    unsigned max_rpm = ARM_MAX_RPM;
    if (road_request(r) && Arm_IsMotion(r)) {
        if (r->id < 5U || r->id > 7U || !r->expected_ppr) return false;
        max_rpm = (unsigned)r->manual->axis[r->id-5U].rpm;
        if (r->rpm > max_rpm) return false;
    }
    if (r->station_jog && (r->id!=6 || r->action!=ARM_JOG || !r->manual ||
        !r->expected_ppr || r->rpm!=ARM_MIN_RPM || r->pulses < -128 || r->pulses > 128)) return false;
    if ((r->fold_target && (r->action != ARM_TARGET || r->rpm > max_rpm)) ||
        (r->preview && !r->fold_target)) return false;
    if (Arm_IsMotion(r) && (r->action == ARM_TARGET || r->expected_ppr)) {
        if ((r->expected_ppr != 3200U && r->expected_ppr != 6400U) ||
            r->lower < -100000 || r->upper > 100000 || r->lower >= r->upper)
            return false;
        if (r->action == ARM_RUN && (r->guard_ms < 150U || r->guard_ms > 1500U)) return false;
        if (r->action == ARM_TARGET)
            return r->rpm >= ARM_MIN_RPM && r->rpm <= 300U &&
                   r->target >= r->lower && r->target <= r->upper;
    }
    if (Arm_IsMotion(r) && (r->rpm < ARM_MIN_RPM || r->rpm > max_rpm)) return false;
    if (r->action == ARM_RUN) return r->pulses == 1 || r->pulses == -1;
    if (r->action == ARM_JOG)
        return r->pulses != 0 && r->pulses >= -ARM_JOG_MAX_PULSES &&
               r->pulses <= ARM_JOG_MAX_PULSES;
    if (r->action == ARM_MARK) return r->point == 1U || r->point == 2U;
    return r->action != ARM_GOTO || r->point <= 2U;
}

const char *Arm_ErrorName(ArmError error)
{
    static const char *const name[] = {
        "ok","args","busy","offline","protocol","config","mode","response",
        "fault","limit","moving","range","speed","unreferenced","unmarked",
        "changed","timeout","lease","reversed","stalled","tx","uart","canceled","ack","brake","collision","low_lift",
        "overload","overshoot"
    };
    return (unsigned)error < sizeof(name)/sizeof(name[0]) ? name[error] : "unknown";
}

ArmError Arm_Health(const ArmSample *s)
{
    /* 3C high byte: calibrated, encoder ready, no homing/protection.
     * Low byte: enabled, no stall. Limit input levels only have switch
     * semantics when the pulse port is actually configured for switches. */
    if ((s->flags & 0x3F8DU) != 0x0301U) return ARM_FAULT;
    if ((s->pulse_mode == 4U && (s->flags & 0x30U) != 0x30U) ||
        (s->pulse_mode == 3U && !(s->flags & 0x10U))) return ARM_LIMIT;
    return ARM_OK;
}

static bool in_window(const ArmTeaching *t, int32_t target)
{
    int32_t lo = t->point[0], hi = t->point[0];
    unsigned i;
    if (t->valid != 7U) return true;
    for (i=1; i<3; ++i) {
        if (t->point[i] < lo) lo = t->point[i];
        if (t->point[i] > hi) hi = t->point[i];
    }
    return target >= lo && target <= hi;
}

/* 一律从本次真实编码器读数计算 FD 增量。上次动作有残差时不会逐段累积。
 * 用 64 位中间量，避免多圈计数靠近 int32 边界时回绕。 */
static int64_t from_zero(int32_t zero, int32_t pulses, uint32_t ppr)
{
    int64_t scaled = (int64_t)pulses * COUNTS_PER_TURN;
    int32_t half = (int32_t)ppr / 2;
    return zero + (scaled + (scaled < 0 ? -half : half)) / (int32_t)ppr;
}

ArmError Arm_Reference(const ArmSample *s, uint32_t ppr, int32_t offset,
                       int32_t low, int32_t high, ArmTeaching *result)
{
    int64_t zero;
    ArmError status = Arm_Health(s);
    if (status != ARM_OK) return status;
    if (s->rpm) return ARM_MOVING;
    if ((s->options & 0x86U) != 6U) return ARM_MODE;
    if (s->response != 1) return ARM_RESPONSE;
    if (s->microsteps != ARM_MICROSTEPS || s->ppr != ppr ||
        ppr != ((s->options & 1U) ? 400U : 200U) * ARM_MICROSTEPS) return ARM_CONFIG;
    if (low >= high || low < -100000 || high > 100000 || offset < low || offset > high)
        return ARM_RANGE;
    zero = from_zero(s->position, -offset, ppr);
    if (zero < INT32_MIN || zero > INT32_MAX ||
        from_zero((int32_t)zero, low, ppr) < INT32_MIN ||
        from_zero((int32_t)zero, high, ppr) > INT32_MAX) return ARM_RANGE;
    memset(result, 0, sizeof(*result));
    result->point[0] = (int32_t)zero;
    result->last = s->position;
    result->options = s->options;
    result->valid = 1U;
    return ARM_OK;
}

static ArmError set_bounds(const ArmRequest *r, const ArmSample *s,
                           const ArmTeaching *t, ArmMove *m)
{
    int64_t low, high;
    if (s->ppr != r->expected_ppr) return ARM_CONFIG;
    low = from_zero(t->point[0], r->lower, s->ppr);
    high = from_zero(t->point[0], r->upper, s->ppr);
    if (low < INT32_MIN || high > INT32_MAX || s->position < low || s->position > high)
        return ARM_RANGE;
    m->bounded = true;
    m->lower = (int32_t)low;
    m->upper = (int32_t)high;
    return ARM_OK;
}

/* 每次 3C、35、36 一组反馈都检查。提前量只降低碰限风险，不能代替限位开关。 */
ArmError Arm_CheckRun(const ArmRequest *r, const ArmMove *m, const ArmSample *s)
{
    uint32_t rpm, buffer, remaining;
    if (!m->bounded) return ARM_OK;
    if (s->position < m->lower || s->position > m->upper) return ARM_LIMIT;
    rpm = distance(s->rpm, 0);
    if (rpm < r->rpm) rpm = r->rpm;
    buffer = (uint32_t)(((uint64_t)rpm * COUNTS_PER_TURN * r->guard_ms + 59999U) / 60000U);
    remaining = distance(s->position, r->pulses > 0 ? m->upper : m->lower);
    return remaining <= buffer + SETTLED_COUNTS ? ARM_BRAKE : ARM_OK;
}

static void position_pulses(const ArmSample *s, ArmMove *m)
{
    m->pulses = as_pulses(m->target, m->origin, s->ppr);
    if (!m->bounded) return;
    /* 就近取整可能多走半个脉冲。若正好贴边，向内收一脉冲。 */
    if (from_zero(m->origin, m->pulses, s->ppr) > m->upper) --m->pulses;
    if (from_zero(m->origin, m->pulses, s->ppr) < m->lower) ++m->pulses;
}

ArmError Arm_Prepare(const ArmRequest *r, const ArmSample *s,
                     ArmTeaching *t, ArmMove *m)
{
    int64_t target;
    uint32_t duration, count;
    ArmError status;
    memset(m, 0, sizeof(*m));
    if (!Arm_Valid(r)) return ARM_ARGS;
    if (r->action == ARM_CLEAR) {
        memset(t, 0, sizeof(*t));
        return ARM_OK;
    }
    if (t->valid && (s->options != t->options || s->microsteps != ARM_MICROSTEPS ||
                     unexpected_position(t, s->position))) {
        memset(t, 0, sizeof(*t));
        if (r->action != ARM_ZERO && r->action != ARM_READ) return ARM_CHANGED;
    }
    status = Arm_Health(s);
    if (status != ARM_OK && status != ARM_LIMIT) t->valid = 0;
    if (t->valid && t->settle && s->rpm == 0) {
        t->last = s->position;
        t->settle = false;
        t->settle_bounded = false;
    }
    if (r->action == ARM_READ) return ARM_OK;
    if (status != ARM_OK) return status;
    if ((s->options & 0x86U) != 6U) return ARM_MODE;
    if (s->microsteps != ARM_MICROSTEPS ||
        s->ppr != ((s->options & 1U) ? 400U : 200U) * ARM_MICROSTEPS) return ARM_CONFIG;
    if (s->rpm != 0) return ARM_MOVING;
    if (r->action == ARM_ZERO) {
        memset(t, 0, sizeof(*t));
        t->valid = 1U;
        t->options = s->options;
        t->point[0] = t->last = s->position;
        return ARM_OK;
    }
    if (r->action != ARM_JOG && r->action != ARM_RUN && !t->valid) return ARM_UNREFERENCED;
    if (r->action == ARM_MARK) {
        t->point[r->point] = t->last = s->position;
        t->valid |= (uint8_t)(1U << r->point);
        return ARM_OK;
    }
    /* Receive-only ACKs keep delayed arrival packets out of polling replies. */
    if (s->response != 1U) return ARM_RESPONSE;
    m->rotate = r->id==5;
    m->emm_accel = r->manual && r->id>=5U && r->id<=7U ?
        (uint8_t)r->manual->emm_accel[r->id-1U] : ARM_ACCEL;
    m->origin = s->position;
    if (r->expected_ppr) {
        if (!(t->valid & 1U)) return ARM_UNREFERENCED;
        status = set_bounds(r, s, t, m);
        if (status != ARM_OK) return status;
    }
    if (r->action == ARM_RUN) {
        m->pulses = r->pulses;
        m->timeout_ms = ARM_MAX_RUN_MS;
        return Arm_CheckRun(r, m, s);
    }
    if (r->action == ARM_TARGET) {
        m->target = (int32_t)from_zero(t->point[0], r->target, s->ppr);
        position_pulses(s, m);
        /* 普通路段定位使用实测相对脉冲。已在用户容差内也必须复读到位位和零速。
         * 上电回位、点动和旧台架仍使用各自的精度判据。 */
        if (road_request(r) && !r->fold_target) {
            uint32_t tol=(uint32_t)r->manual->axis_tol[r->id-5U];
            m->reference=t->point[0];
            m->target_pulses=r->target;
            m->tolerance_pulses=(uint16_t)tol;
            if (distance(m->pulses,0)<=(uint32_t)r->manual->trim_span[r->id-5U]) {
                m->trim=true;
                m->emm_accel=(uint8_t)r->manual->trim_accel[r->id-5U];
            }
            if (r->id==7U) m->reach_settle_ms=(uint16_t)r->manual->reach_settle_ms;
            if ((s->flags & 2U) && distance(as_pulses(s->position,t->point[0],s->ppr),r->target)<=tol)
                m->pulses=0;
        }
        if (!m->pulses) return (s->flags & 2U) ? ARM_OK : ARM_MOVING;
    } else if (r->action == ARM_GOTO) {
        if (!(t->valid & (1U << r->point))) return ARM_UNMARKED;
        m->target = t->point[r->point];
        if (m->bounded && (m->target < m->lower || m->target > m->upper)) return ARM_LIMIT;
        position_pulses(s, m);
        /* Do not silently skip a short taught return just because it
         * falls inside the driver's configurable arrival window. */
        if (!m->pulses) return (s->flags & 2U) ? ARM_OK : ARM_MOVING;
    } else {
        int64_t num = (int64_t)r->pulses * COUNTS_PER_TURN;
        int32_t half = (int32_t)(s->ppr / 2U);
        m->pulses = r->pulses;
        target = (int64_t)s->position + (num + (num < 0 ? -half : half)) / (int32_t)s->ppr;
        if (target < INT32_MIN || target > INT32_MAX ||
            (!road_request(r) && !in_window(t, (int32_t)target)))
            return ARM_RANGE;
        m->target = (int32_t)target;
    }
    if (m->bounded && (m->target < m->lower || m->target > m->upper ||
        from_zero(m->origin, m->pulses, s->ppr) < m->lower ||
        from_zero(m->origin, m->pulses, s->ppr) > m->upper)) return ARM_LIMIT;
    count = distance(m->pulses, 0);
    if (!road_request(r) && r->action != ARM_TARGET && count > ARM_MAX_RETURN_TURNS * s->ppr) return ARM_RANGE;
    duration = (uint32_t)((uint64_t)count * 60000U / (s->ppr * r->rpm));
    /* 路段模式按实际行程计算到位时间，仍逐帧检查进展与续租。 */
    if (!road_request(r) && duration > ((r->manual || r->fold_target) && r->action == ARM_TARGET ?
                    ARM_MAX_RUN_MS : ARM_MAX_TRAVEL_MS))
        return ARM_SPEED;
    m->commanded = (int32_t)from_zero(m->origin, m->pulses, s->ppr);
    if (m->emm_accel && road_request(r) && r->action == ARM_TARGET) {
        /* Emm V5 每增减 1 RPM 需 (256-acc)*50 us。相对匀速行程，
         * 对称加减速最多多用一次升速时间。只补超时预算，到位即结束。 */
        duration += ((uint32_t)r->rpm * (256U - m->emm_accel) + 19U) / 20U;
    }
    m->timeout_ms = duration + ARM_SETTLE_MS;
    m->best = distance(m->origin, m->commanded);
    return ARM_OK;
}

ArmError Arm_Observe(ArmMove *m, const ArmSample *s, uint32_t elapsed, bool *done)
{
    ArmError status = Arm_Health(s);
    int32_t goal = (m->pulses && m->commanded != m->origin) ? m->commanded : m->target;
    if (m->tolerance_pulses) goal=m->target;
    uint32_t error = distance(s->position, goal);
    uint32_t travel = distance(goal, m->origin);
    uint32_t window = travel / 2U;
    bool passed = m->pulses > 0 ? s->position > goal : s->position < goal;
    *done = false;
    if (status != ARM_OK) return status;
    if (m->bounded && (s->position < m->lower || s->position > m->upper))
        return ARM_LIMIT;
    if (window > SETTLED_COUNTS) window = SETTLED_COUNTS;
    /* Use the same rounded relative pulses as ARM rel and the host. */
    bool within=m->tolerance_pulses ?
        distance(as_pulses(s->position,m->reference,s->ppr),m->target_pulses)<=m->tolerance_pulses :
        error<=window;
    if (error > travel + SETTLED_COUNTS) return ARM_REVERSED;
    if (!m->bounded && passed && error > ARM_REFERENCE_DRIFT_COUNTS) return ARM_OVERSHOOT;
    /* 有软限位的定位允许驱动器回到目标，但仍要在规定时间内确认到位。 */
    if (elapsed >= m->timeout_ms)
        return passed && !within ? ARM_OVERSHOOT : ARM_TIMEOUT;
    /* 7 轴到末段后 RPM 可能已经量化为 0，编码仍逐步逼近。
     * 仅在有进展时追加一次预算，不改变 800 ms 停滞、驱动到位位和零速检查。 */
    if (m->reach_settle_ms && !s->rpm && error<=5U*SETTLED_COUNTS &&
        error+8U<m->best && (!within || !(s->flags & 2U))) {
        m->timeout_ms+=m->reach_settle_ms;
        m->reach_settle_ms=0U;
    }
    if (error + 8U < m->best) {
        m->best = error;
        m->last_progress_ms = elapsed;
    }
    /* A previous target's arrival bit or a receipt ACK is insufficient. */
    if ((s->flags & 2U) && !s->rpm && within) {
        *done = ++m->stable >= 2U;
    } else {
        m->stable = 0U;
        /* 回转已接近终点且仍在减速时允许在原总时限内收敛。
         * 不改变位置窗、零速、连续到位或远端停滞判据。 */
        bool settling = m->rotate && m->bounded && error<=2U*SETTLED_COUNTS &&
                        m->best< travel && (s->rpm || m->best<=SETTLED_COUNTS);
        if (!settling && elapsed - m->last_progress_ms >= 800U)
            return passed && !within ? ARM_OVERSHOOT : ARM_STALLED;
    }
    return ARM_OK;
}

/* 只有驱动报告已停稳且仍有小的实测偏差才允许补位。
 * 只用于普通定位，不重试故障、超时或尚未到位的动作。 */
bool Arm_TrimReady(const ArmRequest *r, const ArmMove *m, const ArmSample *s, const ArmTeaching *t)
{
    if (!m->tolerance_pulses || m->trim || !road_request(r) || r->action!=ARM_TARGET ||
        r->fold_target || !t->valid || s->rpm || !(s->flags & 2U) || Arm_Health(s)!=ARM_OK)
        return false;
    uint32_t gap=distance(as_pulses(s->position,t->point[0],s->ppr),r->target);
    return gap>(uint32_t)r->manual->axis_tol[r->id-5U] &&
           gap<=(uint32_t)r->manual->trim_span[r->id-5U] && gap<distance(m->pulses,0);
}

void Arm_Describe(const ArmTeaching *t, ArmReport *r)
{
    r->valid = t->valid;
    if (t->valid) {
        r->relative = as_pulses(r->sample.position, t->point[0], r->sample.ppr);
        if (t->valid & 2U) r->a = as_pulses(t->point[1], t->point[0], r->sample.ppr);
        if (t->valid & 4U) r->b = as_pulses(t->point[2], t->point[0], r->sample.ppr);
    }
}

int32_t Arm_PhaseDelta(uint16_t absolute, int32_t zero_md)
{
    int32_t md=(int32_t)(((uint32_t)absolute*5625U+512U)/1024U);
    return (md-zero_md+540000)%360000-180000;
}
