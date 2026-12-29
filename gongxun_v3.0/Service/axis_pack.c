#include "axis_pack.h"
#include "robot_config.h"
#include "race_config.h"
#include <string.h>

const uint8_t axis_id[AXIS_COUNT] = ROBOT_AXIS_IDS;

static uint8_t emm_accel[AXIS_COUNT];
static bool configured;
static bool road;
static uint32_t kt[AXIS_COUNT], torque;
bool Axes_Road(void) { return road; }
bool Axes_Monitor(void) { return torque != 0; }
bool Axes_Overload(uint8_t id, uint32_t ma)
{
    return torque && id && id<=AXIS_COUNT && (uint64_t)kt[id-1]*ma > (uint64_t)torque*1000U;
}
static uint16_t approach[3];

/* 仅应用已校验的整表或冷启动时更新，运动中禁止改写。 */
void Axes_Configure(const RaceConfig *c)
{
    configured=true;
    road=c->road_mode!=0;
    torque=road ? (uint32_t)c->torque_mnm : 0;
    memcpy(kt,c->kt,sizeof(kt));
    for (unsigned i=0;i<AXIS_COUNT;i++) {
        emm_accel[i]=(uint8_t)c->emm_accel[i];
        if (i>=WHEEL_COUNT) {
            approach[i-WHEEL_COUNT]=(uint16_t)c->finish_rpm[i-WHEEL_COUNT];
        }
    }
}

static uint8_t acceleration(uint8_t id, uint8_t fallback)
{
    return configured && id && id<=AXIS_COUNT ? emm_accel[id-1U] : fallback;
}
uint16_t Axes_FinishRpm(uint8_t id) { return id>=5 && id<=7 ? approach[id-5] : 0; }

bool Axes_Match(uint8_t id, uint32_t options)
{
    return id && id<=AXIS_COUNT && (options & 0x86U)==6U;
}

bool Axes_Position(ZdtFrame *out, uint8_t id, bool negative, uint16_t rpm, uint8_t accel,
                   uint32_t pulses, ZdtPositionMode mode)
{
    return zdt_pack_emm_position(out,id,negative,rpm,acceleration(id,accel),pulses,mode);
}

bool Axes_Pack(const uint8_t ids[AXIS_COUNT], const AxisTarget targets[AXIS_COUNT],
               ZdtBatch *out)
{
    ZdtFrame frames[AXIS_COUNT];
    unsigned i, j, count = 0;
    if (!out) return false;
    out->length = 0;
    if (!ids || !targets) return false;
    for (i = 0; i < AXIS_COUNT; ++i) {
        const AxisTarget *t = &targets[i];
        const bool negative = t->target < 0;
        uint32_t value = negative ? 0U - (uint32_t)t->target : (uint32_t)t->target;
        if (t->mode == AX_SKIP) continue;
        if (!ids[i]) return false;
        for (j = 0; j < AXIS_COUNT; ++j)
            if (j != i && ids[j] == ids[i]) return false;
        switch (t->mode) {
        case AX_SPEED:
            if (value > 3000U || !t->accel ||
                !zdt_pack_emm_speed(&frames[count],ids[i],negative,(uint16_t)value,
                                    acceleration(ids[i],t->accel))) return false;
            break;
        case AX_RELATIVE:
        case AX_ABSOLUTE:
            if (!t->limit || !t->accel ||
                !Axes_Position(&frames[count], ids[i], negative, t->limit,
                                     t->accel, value,
                                     t->mode == AX_ABSOLUTE ? ZDT_ABSOLUTE : ZDT_RELATIVE_TO_CURRENT))
                return false;
            break;
        case AX_STOP:
            if (!zdt_pack_stop(&frames[count], ids[i])) return false;
            break;
        default: return false;
        }
        count++;
    }
    return count && zdt_pack_emm_batch(out,frames,(uint8_t)count);
}
