#include "fault_log.h"
#include "board.h"
#include <stdio.h>
#include <string.h>

#define FAULT_MAGIC 0xA5U

static const char *const fault_names[] = {
    "",                    /* 0: none */
    "need_zero",           /* E01 */
    "not_folded",          /* E02 */
    "arm_config",          /* E03 */
    "axis_range",          /* E04 */
    "axis_stall",          /* E05 */
    "axis_offline",        /* E06 */
    "axis_ack",            /* E07 */
    "axis_speed",          /* E08 */
    "axis_fault",          /* E09 */
    "arm_busy",            /* E10 */
    "wheel_not_stopped",   /* E11 */
    "wheel_feedback",      /* E12 */
    "drive_feedback",      /* E13 */
    "drive_busy",          /* E14 */
    "imu_stale",           /* E15 */
    "yaw",                 /* E16 */
    "distance",            /* E17 */
    "cross_track",         /* E18 */
    "pi_lost",             /* E19 */
    "no_route",            /* E20 */
    "map_size",            /* E21 */
    "qr_timeout",          /* E22 */
    "vision_timeout",      /* E23 */
    "vision_limit",        /* E24 */
    "screen_port",         /* E25 */
    "screen_tx",           /* E26 */
    "screen_uart",         /* E27 */
    "screen_page",         /* E28 */
    "screen_protocol",     /* E29 */
    "screen_frame",        /* E30 */
    "screen_timeout",      /* E31 */
    "screen_text",         /* E32 */
    "screen_value",        /* E33 */
    "pi_radar",            /* E34 */
    "pi_camera",           /* E35 */
    "pi_display",          /* E36 */
    "pi_calibration",      /* E37 */
    "pi_error",            /* E38 */
    "ports",               /* E39 */
    "dispatch",            /* E40 */
    "action_timeout",      /* E41 */
    "round_timeout",       /* E42 */
    "incomplete",          /* E43 */
    "inventory",           /* E44 */
    "carrying",            /* E45 */
    "no_progress",         /* E46 */
    "recipe",              /* E47 */
    "trial",               /* E48 */
    "canceled",            /* E49 */
    "unknown",             /* E50, keep existing stored codes stable */
    "host_lost",           /* E51 */
    "xy_invalid",          /* E52 */
    "xy_limit",            /* E53 */
    "xy_disagree",         /* E54 */
    "xy_rest",             /* E55 */
    "turn_space",          /* E56 */
    "turn_failed",         /* E57 */
    "pose_lost"            /* E58 */
};

#define FAULT_COUNT (sizeof(fault_names) / sizeof(fault_names[0]))

static FaultRecord last_record;
static bool has_record;
static uint16_t last_seq;

uint8_t Fault_Id(const char *error)
{
    unsigned i;
    if (!error || !error[0] || (error[0] == '-' && error[1] == '\0')) return 0U;
    for (i = 1U; i < FAULT_COUNT; ++i)
        if (!strcmp(error, fault_names[i])) return (uint8_t)i;
    return 50U;
}

const char *Fault_Name(uint8_t id)
{
    if (!id) return "-";
    if (id < FAULT_COUNT) return fault_names[id];
    return "unknown";
}

void Fault_Code(const char *error, char out[5])
{
    uint8_t id = Fault_Id(error);
    if (!id) {
        out[0] = '-';
        out[1] = '\0';
        return;
    }
    snprintf(out, 5U, "E%02u", (unsigned)id);
}

static uint8_t record_checksum(const uint32_t w[4])
{
    uint32_t acc = (w[0] & 0xFFFFUL) ^ w[1] ^ w[2] ^ w[3];
    acc = (acc & 0xFFFFUL) ^ (acc >> 16);
    acc = (acc & 0xFFUL) ^ (acc >> 8);
    return (uint8_t)acc;
}

static void pack_record(const FaultRecord *r, uint32_t w[4])
{
    uint32_t t16 = r->elapsed_ms > 65535U ? 65535U : r->elapsed_ms;
    uint32_t s = (uint32_t)(r->stage & 0x0FU) | ((uint32_t)(r->action & 0x0FU) << 4);
    uint32_t bi = (uint32_t)(r->batch & 0x03U) | ((uint32_t)(r->item & 0x3FU) << 2);
    uint32_t pp = (uint32_t)(r->pick & 0x0FU) | ((uint32_t)(r->put & 0x0FU) << 4);
    w[0] = ((uint32_t)FAULT_MAGIC << 24) | (uint32_t)r->seq;
    w[1] = (uint32_t)r->code_id | (s << 8) | (bi << 16) | (pp << 24);
    w[2] = t16 | ((uint32_t)r->tolerated << 16);
    w[3] = (uint32_t)(uint16_t)r->x_mm | ((uint32_t)(uint16_t)r->y_mm << 16);
    w[0] |= (uint32_t)record_checksum(w) << 16;
}

static bool unpack_record(const uint32_t w[4], FaultRecord *r)
{
    uint32_t s, bi, pp;
    if ((w[0] >> 24) != FAULT_MAGIC) return false;
    if (((w[0] >> 16) & 0xFFUL) != record_checksum(w)) return false;
    memset(r, 0, sizeof(*r));
    r->seq = (uint16_t)(w[0] & 0xFFFFUL);
    r->code_id = (uint8_t)(w[1] & 0xFFUL);
    s = (w[1] >> 8) & 0xFFUL;
    bi = (w[1] >> 16) & 0xFFUL;
    pp = (w[1] >> 24) & 0xFFUL;
    r->stage = (uint8_t)(s & 0x0FU);
    r->action = (uint8_t)((s >> 4) & 0x0FU);
    r->batch = (uint8_t)(bi & 0x03U);
    r->item = (uint8_t)((bi >> 2) & 0x3FU);
    r->pick = (uint8_t)(pp & 0x0FU);
    r->put = (uint8_t)((pp >> 4) & 0x0FU);
    r->elapsed_ms = w[2] & 0xFFFFUL;
    r->tolerated = (uint8_t)((w[2] >> 16) & 0xFFUL);
    r->x_mm = (int16_t)(w[3] & 0xFFFFUL);
    r->y_mm = (int16_t)((w[3] >> 16) & 0xFFFFUL);
    return r->code_id > 0U && r->code_id < FAULT_COUNT;
}

void FaultLog_Init(void)
{
    uint32_t w[4];
    has_record = false;
    last_seq = 0U;
    memset(&last_record, 0, sizeof(last_record));
    if (Board_FaultLoad(w) && unpack_record(w, &last_record)) {
        has_record = true;
        last_seq = last_record.seq;
    }
}

void FaultLog_Record(const Race *race, const char *error_override, MatchStage stage_override)
{
    uint32_t w[4];
    const char *err = error_override ? error_override : (race ? race->error : NULL);
    uint8_t id = Fault_Id(err);
    if (!id) return;
    memset(&last_record, 0, sizeof(last_record));
    last_seq = (uint16_t)(last_seq + 1U);
    if (!last_seq) last_seq = 1U;
    last_record.seq = last_seq;
    last_record.code_id = id;
    if (race) {
        last_record.stage = (uint8_t)(error_override ? stage_override : race->segment);
        last_record.action = race->order.ticket ? (uint8_t)race->order.action.type : 0x0FU;
        last_record.batch = race->batch;
        last_record.item = race->item;
        last_record.pick = race->match.actual.picked;
        last_record.put = race->match.actual.placed;
        last_record.tolerated = race->tolerated;
        last_record.elapsed_ms = race->elapsed;
        last_record.x_mm = (int16_t)(race->position.x > 32767 ? 32767 :
                                     race->position.x < -32768 ? -32768 : race->position.x);
        last_record.y_mm = (int16_t)(race->position.y > 32767 ? 32767 :
                                     race->position.y < -32768 ? -32768 : race->position.y);
    } else {
        last_record.stage = (uint8_t)stage_override;
        last_record.action = 0x0FU;
    }
    has_record = true;
    pack_record(&last_record, w);
    Board_FaultSave(w);
}

const FaultRecord *FaultLog_Last(void)
{
    return has_record ? &last_record : NULL;
}

void FaultLog_Clear(void)
{
    has_record = false;
    last_seq = 0U;
    memset(&last_record, 0, sizeof(last_record));
    Board_FaultClear();
}

void FaultLog_Format(char *out, unsigned size)
{
    const char *act;
    if (!has_record) {
        snprintf(out, size, "FAULT state=none");
        return;
    }
    act = last_record.action == 0x0FU ? "-" : Recipe_Name((ActionType)last_record.action);
    snprintf(out, size,
             "FAULT state=saved seq=%u code=E%02u error=%s stage=%s action=%s "
             "batch=%u item=%u pick=%u put=%u ms=%lu x=%ld y=%ld tol=%u",
             (unsigned)last_record.seq, (unsigned)last_record.code_id,
             Fault_Name(last_record.code_id), Match_StageName((MatchStage)last_record.stage),
             act, (unsigned)last_record.batch, (unsigned)last_record.item,
             (unsigned)last_record.pick, (unsigned)last_record.put,
             (unsigned long)last_record.elapsed_ms,
             (long)last_record.x_mm, (long)last_record.y_mm,
             (unsigned)last_record.tolerated);
}
