#include "arm.h"
#include "robot_config.h"
#include <string.h>

#define COUNTS_PER_TURN 65536L
#define SETTLED_COUNTS 146U  /* 0.8 degrees at the motor */
#define DRIFT_COUNTS 512U    /* invalidate an unexplained change between commands */

static uint32_t distance(int32_t a, int32_t b)
{
    return a >= b ? (uint32_t)a - (uint32_t)b : (uint32_t)b - (uint32_t)a;
}

/* Round symmetrically without overflowing near a signed multi-turn boundary. */
static int32_t as_pulses(int32_t position, int32_t origin, uint32_t ppr)
{
    int64_t x = ((int64_t)position - origin) * ppr;
    return (int32_t)((x + (x < 0 ? -32768L : 32768L)) / COUNTS_PER_TURN);
}

bool Arm_IsMotion(const ArmRequest *r)
{
    return r->action == ARM_GOTO || r->action == ARM_JOG || r->action == ARM_RUN;
}

bool Arm_Valid(const ArmRequest *r)
{
    if (!r || (unsigned)r->action > ARM_RUN) return false;
    if (Arm_IsMotion(r) && (r->rpm < ARM_MIN_RPM || r->rpm > ARM_MAX_RPM)) return false;
    if (r->action == ARM_RUN) return r->pulses == 1 || r->pulses == -1;
    if (r->action == ARM_JOG)
        return r->pulses != 0 && r->pulses >= -ARM_JOG_MAX_PULSES &&
               r->pulses <= ARM_JOG_MAX_PULSES;
    if (r->action == ARM_MARK) return r->point == 1U || r->point == 2U;
    return r->action != ARM_GOTO || r->point <= 2U;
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
                     (!t->settle && distance(s->position, t->last) > DRIFT_COUNTS))) {
        memset(t, 0, sizeof(*t));
        if (r->action != ARM_ZERO && r->action != ARM_READ) return ARM_CHANGED;
    }
    status = Arm_Health(s);
    if (status != ARM_OK) t->valid = 0;
    if (t->valid && t->settle && s->rpm == 0) {
        t->last = s->position;
        t->settle = false;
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
    m->origin = s->position;
    if (r->action == ARM_RUN) {
        m->pulses = r->pulses;
        m->timeout_ms = ARM_MAX_RUN_MS;
        return ARM_OK;
    }
    if (r->action == ARM_GOTO) {
        if (!(t->valid & (1U << r->point))) return ARM_UNMARKED;
        m->target = t->point[r->point];
        m->pulses = as_pulses(m->target, m->origin, s->ppr);
        /* Do not silently skip a short taught return just because it
         * falls inside the driver's configurable arrival window. */
        if (!m->pulses) return (s->flags & 2U) ? ARM_OK : ARM_MOVING;
    } else {
        int64_t num = (int64_t)r->pulses * COUNTS_PER_TURN;
        int32_t half = (int32_t)(s->ppr / 2U);
        m->pulses = r->pulses;
        target = (int64_t)s->position + (num + (num < 0 ? -half : half)) / (int32_t)s->ppr;
        if (target < INT32_MIN || target > INT32_MAX || !in_window(t, (int32_t)target))
            return ARM_RANGE;
        m->target = (int32_t)target;
    }
    count = distance(m->pulses, 0);
    if (count > ARM_MAX_RETURN_TURNS * s->ppr) return ARM_RANGE;
    duration = count * 60000U / (s->ppr * r->rpm);
    if (duration > ARM_MAX_TRAVEL_MS) return ARM_SPEED;
    m->timeout_ms = duration + ARM_SETTLE_MS;
    m->best = distance(m->origin, m->target);
    return ARM_OK;
}

ArmError Arm_Observe(ArmMove *m, const ArmSample *s, uint32_t elapsed, bool *done)
{
    ArmError status = Arm_Health(s);
    uint32_t error = distance(s->position, m->target);
    uint32_t travel = distance(m->target, m->origin);
    uint32_t window = travel / 2U;
    *done = false;
    if (status != ARM_OK) return status;
    if (elapsed >= m->timeout_ms) return ARM_TIMEOUT;
    if (window > SETTLED_COUNTS) window = SETTLED_COUNTS;
    if (error > travel + SETTLED_COUNTS) return ARM_REVERSED;
    if ((m->pulses > 0 ? s->position > m->target : s->position < m->target) &&
        error > DRIFT_COUNTS) return ARM_RANGE;
    if (error + 8U < m->best) {
        m->best = error;
        m->last_progress_ms = elapsed;
    }
    /* A previous target's arrival bit or a receipt ACK is insufficient. */
    if ((s->flags & 2U) && !s->rpm && error <= window) {
        *done = ++m->stable >= 2U;
    } else {
        m->stable = 0U;
        if (elapsed - m->last_progress_ms >= 800U) return ARM_STALLED;
    }
    return ARM_OK;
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
