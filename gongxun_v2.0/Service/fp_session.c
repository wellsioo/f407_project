#include "fp_session.h"
#include <string.h>

void FpSession_Init(FpSession *s, uint32_t now)
{
    memset(s, 0, sizeof(*s));
    s->last_ms = now;
}

void FpSession_Enable(FpSession *s, uint32_t now)
{
    if (s->error || s->enabled) return;
    s->enabled = true;
    s->last_ms = now;
}

void FpSession_Fail(FpSession *s, const char *reason)
{
    if (s->error) return;
    s->error = reason;
    s->enabled = false;
    if (s->arm_state == 1) s->arm_state = 3;
}

void FpSession_Tick(FpSession *s, uint32_t now)
{
    if (!s->enabled) return;
    if (now - s->last_ms >= 300U) FpSession_Fail(s, "fp_lost");
    if (s->arm_state == 1 && now - s->arm_ms >= 30000U) FpSession_Fail(s, "fp_arm_timeout");
}

/* 备份 mission.hpp 每圈 18 步，其中 1、6、14 为到站。第 37 步仅返程。
 * 任务码留在树莓派。这里只核对能从动作中观察到的工位关系。 */
static bool next_action(FpSession *s, const FpFrame *f)
{
    static const uint8_t verbs[18] = {0,1,1,1,6,0,2,2,2,3,3,3,6,0,4,4,4,6};
    static const uint8_t slots[18] = {0,1,2,3,0,0,1,2,3,1,2,3,0,0,1,2,3,0};
    unsigned id = s->action.a + 1U;
    unsigned i, op, index, lap, ring = f->b >> 8, slot = f->b & 255U;
    while (id <= 36U && !verbs[(id-1U)%18U]) ++id;
    if (id > 36U || f->a != id) return false;
    index = (id-1U)%18U;
    lap = id > 18U ? 2U : 1U;
    op = verbs[index];
    if (lap == 2U && op == 4U) op = 5U;
    if (f->c != op + 256U*lap || slot != slots[index]) return false;
    if (op == 1U || op == 6U) return ring == 0;
    if (!ring || ring > 3U) return false;
    if (op == 3U || op == 4U) return s->process[slot-1] == ring;
    /* 同圈加工落点、第二圈码垛落点都应构成排列。 */
    {
        uint8_t *target = op == 2U ? s->process : s->base;
        for (i = 0; i < slot-1; ++i) if (target[i] == ring) return false;
        target[slot-1] = (uint8_t)ring;
    }
    return true;
}

static FpEvent fail(FpSession *s, const char *reason)
{
    FpSession_Fail(s, reason);
    return FP_ABORT;
}

FpEvent FpSession_Input(FpSession *s, const FpFrame *f, uint32_t now, bool drive_busy)
{
    uint16_t diff = (uint16_t)(f->seq - s->last_seq);
    FpSession_Tick(s, now);
    if (s->error) return FP_ABORT;
    if (f->type == 2) return FP_ADVICE;   /* 独立建议序号，不能续执行许可 */
    if (f->type != 3 && f->type != 4) return FP_IGNORE;
    /* 准备和执行共用序号窗口。旧停帧不能续期，启用也不清除窗口。
     * 对端重启失序时由重新准备建立新会话，不在运动中猜测重启。 */
    if (s->have_seq && (!diff || diff >= 0x8000U)) return FP_IGNORE;
    s->last_seq = f->seq;
    s->have_seq = true;
    s->last_ms = now;
    if (!s->enabled) return FP_IGNORE;
    if (f->flags > 1) return fail(s, "fp_flags");
    if (!f->flags) {
        if (s->arm_state == 1) return fail(s, "fp_arm_revoked");
        return FP_STOP;
    }
    if (f->type == 3) {
        if (s->arm_state == 1 || (s->arm_state == 2 && (s->action.c & 255U) != 6U))
            return fail(s, "fp_overlap");
        if (f->a > 2400U || f->b > 2400U || f->c >= 36000U)
            return fail(s, "fp_target");
        return FP_DRIVE;
    }
    if (drive_busy) return fail(s, "fp_overlap");
    if (s->arm_state && f->a == s->action.a) {
        if (s->action.b != f->b || s->action.c != f->c) return fail(s, "fp_changed");
        return FP_IGNORE;
    }
    if (s->arm_state == 1 || !next_action(s, f)) return fail(s, "fp_step");
    s->action = *f;
    s->arm_ms = now;
    s->arm_state = 1;
    return FP_ARM;
}

void FpSession_ArmDone(FpSession *s, bool ok)
{
    unsigned op = s->action.c & 255U;
    if (!s->enabled || s->arm_state != 1) return;
    if (!ok) { FpSession_Fail(s, "fp_arm"); return; }
    s->arm_state = 2;
    if (op == 1 || op == 3) ++s->picked;
    if (op == 2 || op == 4 || op == 5) ++s->placed;
}

void FpSession_Status(const FpSession *s, FpFrame *out, uint16_t seq, bool drive_busy)
{
    out->type = 5;
    out->seq = seq;
    out->a = s->action.a;
    out->b = s->arm_state;
    out->c = 0;
    out->flags = (uint8_t)((s->enabled ? 3U : 0U) | (s->error ? 4U : 0U) |
                           (drive_busy ? 8U : 0U));
}

void FpSession_Pose(FpFrame *out, uint16_t seq, uint16_t x, uint16_t y, uint16_t yaw, bool valid)
{
    out->type = 1;
    out->seq = seq;
    out->a = x;
    out->b = y;
    out->c = yaw;
    out->flags = (uint8_t)(valid && x <= 2400U && y <= 2400U && yaw < 36000U);
}
