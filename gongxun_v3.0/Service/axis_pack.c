#include "axis_pack.h"
#include "robot_config.h"
#include "race_config.h"
#include <string.h>

const uint8_t axis_id[AXIS_COUNT] = ROBOT_AXIS_IDS;

static uint8_t x_mask;
static bool road;
static uint32_t kt[AXIS_COUNT], torque;
bool Axes_Road(void) { return road; }
bool Axes_Monitor(void) { return torque != 0; }
bool Axes_Overload(uint8_t id, uint32_t ma)
{
    return torque && id && id<=AXIS_COUNT && (uint64_t)kt[id-1]*ma > (uint64_t)torque*1000U;
}
static uint16_t ramp[AXIS_COUNT], approach[3], motor_ppr[AXIS_COUNT];

/* 仅应用已校验的整表或冷启动时更新，运动中禁止改写。 */
void Axes_Configure(const RaceConfig *c)
{
    x_mask=0;
    road=c->road_mode!=0;
    torque=road ? (uint32_t)c->torque_mnm : 0;
    memcpy(kt,c->kt,sizeof(kt));
    for (unsigned i=0;i<AXIS_COUNT;i++) {
        if (c->drive_x[i]) x_mask |= 1U<<i;
        ramp[i]=(uint16_t)c->x_ramp[i];
        motor_ppr[i]=0;
        if (i>=WHEEL_COUNT) {
            motor_ppr[i]=(uint16_t)c->axis[i-WHEEL_COUNT].ppr;
            approach[i-WHEEL_COUNT]=(uint16_t)c->finish_rpm[i-WHEEL_COUNT];
        }
    }
}

bool Axes_X(uint8_t id) { return id && id<=AXIS_COUNT && (x_mask & (1U<<(id-1U))); }
uint16_t Axes_Ramp(uint8_t id) { return id && id<=AXIS_COUNT ? ramp[id-1U] : 0; }
uint16_t Axes_FinishRpm(uint8_t id) { return id>=5 && id<=7 ? approach[id-5] : 0; }

bool Axes_Match(uint8_t id, uint32_t options)
{
    return (options & 0x86U)==(Axes_X(id) ? 4U : 6U);
}

void Axes_WheelType(uint8_t id, uint32_t options)
{
    if (id && id<=WHEEL_COUNT) motor_ppr[id-1U]=(options&1U) ? 6400U : 3200U;
}

bool Axes_Position(ZdtFrame *out, uint8_t id, bool negative, uint16_t rpm, uint8_t accel,
                   uint32_t pulses, ZdtPositionMode mode)
{
    if (!Axes_X(id)) return zdt_pack_emm_position(out,id,negative,rpm,accel,pulses,mode);
    if (id>AXIS_COUNT || !motor_ppr[id-1U] || rpm>3000U) return false;
    uint32_t angle=zdt_x_angle(pulses,motor_ppr[id-1U]);
    return (!pulses || angle) && zdt_pack_x_position(out,id,negative,(uint16_t)(rpm*10U),
                                       Axes_Ramp(id),Axes_Ramp(id),angle,mode);
}

/* 不能假设 AA 接收端能跳过异构 F6/FD。两种格式各自成帧，一次提交给
 * UART。含地址 1 的包最后发，避免地址 1 的应答与下一包争抢半双工线路。 */
static bool batches(ZdtBatch *out, ZdtFrame *frames, unsigned count)
{
    ZdtBatch part;
    unsigned split=0;
    bool last_x=Axes_X(1);
    for (unsigned i=0;i<count;i++) {
        if (Axes_X(frames[i].data[0])!=last_x) {
            ZdtFrame tmp=frames[i]; frames[i]=frames[split]; frames[split++]=tmp;
        }
    }
    for (unsigned i=0;i<2;i++) {
        unsigned n=i ? count-split : split;
        ZdtFrame *p=i ? frames+split : frames;
        if (!n) continue;
        if (!(Axes_X(p->data[0]) ? zdt_pack_x_batch(&part,p,(uint8_t)n)
                                 : zdt_pack_emm_batch(&part,p,(uint8_t)n)) ||
            out->length+part.length>sizeof(out->data)) { out->length=0; return false; }
        memcpy(out->data+out->length,part.data,part.length);
        out->length+=part.length;
    }
    return count!=0;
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
                !(Axes_X(ids[i]) ? zdt_pack_x_speed(&frames[count], ids[i],negative,
                                  (uint16_t)(value*10U),Axes_Ramp(ids[i])) :
                  zdt_pack_emm_speed(&frames[count], ids[i], negative,(uint16_t)value,t->accel))) return false;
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
    return batches(out,frames,count);
}
