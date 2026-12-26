#include "axis_pack.h"
#include "robot_config.h"

const uint8_t axis_id[AXIS_COUNT] = ROBOT_AXIS_IDS;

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
                !zdt_pack_emm_speed(&frames[count], ids[i], negative,
                                  (uint16_t)value, t->accel)) return false;
            break;
        case AX_RELATIVE:
        case AX_ABSOLUTE:
            if (!t->limit || !t->accel ||
                !zdt_pack_emm_position(&frames[count], ids[i], negative, t->limit,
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
    return zdt_pack_emm_batch(out, frames, (uint8_t)count);
}
