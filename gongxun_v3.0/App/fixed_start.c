/* 单圈回读用于已摆在实物收车标记附近的三轴。 */
#include "fixed_start.h"
#include "arm_fold.h"
#include "axis_pack.h"
#include "motor_bus.h"
#include "race_app.h"
#include "console.h"
#include <string.h>

static struct {
    const RaceConfig *cfg;
    ArmTeaching points[ARM_AXES];
    uint32_t began, next;
    unsigned sample, failed_axis, wheel, refs;
    const char *last;
    StartMode mode;
    bool active, waiting, power, match, known_origin, datum, home, homing, needs_home, canceled;
} task;

static int32_t wheel_zero[WHEEL_COUNT];
static uint8_t wheel_mask;
static ArmTeaching origin[ARM_AXES];
static struct {
    int32_t offset[ARM_AXES], ppr[ARM_AXES], datum_md[ARM_AXES];
} basis;
static bool origin_valid;

void FixedStart_Init(void) { memset(&task, 0, sizeof(task)); origin_valid=false; wheel_mask=0; }

void FixedStart_ReportWheels(void)
{
    for (unsigned i=0;i<WHEEL_COUNT;i++) {
        if (wheel_mask&(1U<<i)) Console_Print("DATUM wheel=%u initial=%ld\r\n",i+1U,(long)wheel_zero[i]);
        else Console_Print("DATUM wheel=%u initial=NA\r\n",i+1U);
    }
}
static int32_t lift_origin(const RaceConfig *cfg)
{
    return RaceConfig_HasDatum(cfg) ? 0 : cfg->safe_lift;
}
static bool same_basis(const RaceConfig *cfg)
{
    if (!origin_valid || basis.offset[0]!=cfg->folded_rotate ||
        basis.offset[1]!=lift_origin(cfg) || basis.offset[2]!=cfg->folded_reach) return false;
    for (unsigned i=0; i<ARM_AXES; ++i)
        if (basis.ppr[i]!=cfg->axis[i].ppr ||
            basis.datum_md[i]!=cfg->datum_md[i]) return false;
    return true;
}
bool FixedStart_Restore(const RaceConfig *cfg)
{
    if (task.active || !same_basis(cfg)) return false;
    /* 保留原零点，下次采样核对驱动配置和全局行程。 */
    return MotorBus_References(origin);
}
bool FixedStart_Busy(void) { return task.active; }
const char *FixedStart_Last(void) { return task.last ? task.last : "idle"; }
unsigned FixedStart_Axis(void) { return task.failed_axis; }
bool FixedStart_Failed(void) { return task.failed_axis != 0; }

bool FixedStart_Begin(const RaceConfig *cfg, bool power, bool match, StartMode mode, uint32_t now)
{
    if (task.active || ArmFold_Busy() || !MotorBus_Idle()) return false;
    memset(&task, 0, sizeof(task));
    task.active = true;
    task.last = "checking";
    task.cfg = cfg;
    task.power = power;
    task.match = match;
    task.mode=mode;
    task.known_origin=mode!=START_DATUM && same_basis(cfg);
    task.datum=RaceConfig_HasDatum(cfg);
    task.home=task.datum && mode==START_VERIFY && !task.known_origin && cfg->boot_rpm;
    if (wheel_mask) task.wheel=WHEEL_COUNT;
    task.began = now;
    task.next = now + (power ? (cfg->road_mode ? 6U : 1500U) : 0U);
    Console_Print("DATUM state=checking match=%u\r\n", (unsigned)match);
    return true;
}

static void failed(const char *why)
{
    task.active = false;
    task.last = why;
    if (strcmp(why, "canceled"))
        task.failed_axis = task.homing ? ArmFold_Axis() : axis_id[WHEEL_COUNT + task.sample % ARM_AXES];
    Console_Print("ERR DATUM id=%u reason=%s\r\n", task.failed_axis, why);
}

void FixedStart_Cancel(void)
{
    if (task.active) {
        if (task.homing) {
            ArmFold_Cancel();
            task.canceled=true;
            return;
        }
        MotorBus_Stop();
        failed("canceled");
    }
}

static const char *sample_axis(const MotorOutcome *out, unsigned axis)
{
    const RaceConfig *c = task.cfg;
    const AxisLimit *limit = &c->axis[axis];
    const ArmSample *s = &out->arm.sample;
    ArmTeaching point;
    int32_t offset = axis == ARM_ROTATE ? c->folded_rotate :
                     axis == ARM_LIFT ? lift_origin(c) : c->folded_reach;
    ArmError error;
    if (!out->ok || out->reason != MOTOR_ARM || out->arm.action != ARM_READ ||
        out->arm.id != axis_id[WHEEL_COUNT+axis]) return "axis_offline";
    if (task.mode==START_CONFIRM && task.known_origin) {
        /* 已有的多圈坐标不能再按单圈相位折回零位附近。 */
        if (!(out->arm.valid&1U)) return "unreferenced";
        task.refs|=1U<<axis;
        return NULL;
    }
    if (task.datum) {
        if (!out->arm.has_absolute) return "no_absolute";
        int32_t d=Arm_PhaseDelta(out->arm.absolute,c->datum_md[axis])*limit->ppr;
        if (c->boot_signs>=0 && (c->boot_signs&(1U<<axis))) d=-d;
        if (task.mode==START_CONFIRM) {
            /* 首次人工确认按距离永久零位最近的一圈恢复偏移，不把当前位置当成永久零点。 */
            if (c->boot_signs<0 && (d>=180000 || d<=-180000)) return "direction_unknown";
        } else {
            /* A datum capture still requires the actual zero mark. Cold
               verification also accepts the parked lift, not the gap. */
            int32_t park=axis==ARM_LIFT && task.mode==START_VERIFY ? c->safe_lift : 0;
            int64_t diff=(int64_t)d-(int64_t)park*360000;
            if ((d>80*360000L || d< -80*360000L) &&
                (diff>80*360000L || diff< -80*360000L)) return "datum_range";
            if (task.known_origin && (out->arm.valid&1U)) {
                int32_t rel=out->arm.relative;
                if ((rel>80 || rel< -80) && (rel>park+80 || rel<park-80)) return "datum_range";
            }
        }
        if (task.home || task.mode==START_CONFIRM || (axis==ARM_LIFT && c->safe_lift && task.mode==START_VERIFY)) {
            offset=(d+(d>=0 ? 180000 : -180000))/360000;
        } else if (task.sample>=ARM_AXES && (d>720000 || d< -720000)) task.needs_home=true;
    }
    error = Arm_Reference(s, (uint32_t)limit->ppr, offset, limit->min, limit->max, &point);
    if (error == ARM_RANGE) return "range";
    if (error == ARM_MOVING) return "axis_moving";
    if (error != ARM_OK) return "arm_config";
    if (task.sample >= ARM_AXES) {
        /* 第二次采样跨过其余两轴。两次间漂移不超过两个驱动脉冲。 */
        int64_t drift = (int64_t)s->position - task.points[axis].last;
        if (drift * limit->ppr > 2*65536 || drift * limit->ppr < -2*65536 ||
            point.options != task.points[axis].options) return "axis_moving";
        if (task.known_origin && (out->arm.valid & 1U)) task.refs|=1U<<axis;
    }
    task.points[axis] = point;
    return NULL;
}

void FixedStart_Poll(uint32_t now)
{
    MotorOutcome out;
    unsigned axis;
    if (!task.active) return;
    if (task.homing) {
        if (ArmFold_Busy()) { ArmFold_Keep(now); return; }
        if (!MotorBus_Idle()) return;
        if (task.canceled || !ArmFold_Done()) {
            MotorBus_References(NULL);
            failed(task.canceled ? "canceled" : "boot_home");
            return;
        }
        goto ready;
    }
    if (now - task.began >= (task.power ? 15000U : 4000U)) { failed("axis_offline"); return; }
    if ((int32_t)(now-task.next) < 0) return;
    if (task.power && task.cfg->road_mode && task.wheel<WHEEL_COUNT) {
        if (!task.waiting) {
            task.waiting=MotorBus_Query(axis_id[task.wheel],ZDT_POSITION,now);
            return;
        }
        if (!MotorBus_Result(&out)) return;
        task.waiting=false;
        if (!out.ok || out.reason!=MOTOR_REPLY) {
            Console_Print("WARN wheel=%u initial=NA\r\n",task.wheel+1U);
        } else {
            wheel_zero[task.wheel]=out.read_position;
            wheel_mask|=(uint8_t)(1U<<task.wheel);
            Console_Print("DATUM wheel=%u initial=%ld\r\n",task.wheel+1U,(long)out.read_position);
        }
        task.next=now+6U;
        ++task.wheel;
        return;
    }
    axis = task.sample % ARM_AXES;
    if (!task.waiting) {
        ArmRequest read = {.action = ARM_READ, .read_absolute=task.datum &&
                           !(task.mode==START_CONFIRM && task.known_origin)};
        read.id = axis_id[WHEEL_COUNT+axis];
        task.waiting = MotorBus_Arm(&read, now);
        return;
    }
    if (!MotorBus_Result(&out)) return;
    task.waiting = false;
    {
        const char *error = sample_axis(&out, axis);
        if (error) {
            /* 冷启动允许驱动器稍后上电。已知的运动、比例或状态错误立即中止。 */
            if (task.power && !strcmp(error, "axis_offline")) {
                task.sample = 0;
                task.next = now + 400U;
            } else failed(error);
            return;
        }
    }
    if (++task.sample < (task.mode==START_CONFIRM ? ARM_AXES : 2U*ARM_AXES)) {
        if (task.sample == ARM_AXES) task.next = now + 160U;
        return;
    }
    if (task.needs_home && !task.known_origin) {
        failed("home_not_enabled");
        return;
    }
    if (!task.known_origin && (task.mode!=START_VERIFY || task.datum)) {
        if (!MotorBus_References(task.points)) { failed("busy"); return; }
        if (task.home) {
            task.homing=true;
            ArmFold_Begin(task.cfg,(uint16_t)task.cfg->boot_rpm,true,now);
            return;
        }
        task.refs=7U;
    }
ready:
    if (task.homing) task.refs=7U;
    if (task.refs==7U && !task.known_origin && task.cfg->road_mode &&
        (task.mode==START_CONFIRM || RaceConfig_HasDatum(task.cfg) || task.power || !origin_valid)) {
        memcpy(origin,task.points,sizeof(origin));
        for (unsigned i=0; i<ARM_AXES; ++i) origin[i].settle=true;
        basis.offset[0]=task.cfg->folded_rotate;
        basis.offset[1]=lift_origin(task.cfg);
        basis.offset[2]=task.cfg->folded_reach;
        for (unsigned i=0;i<ARM_AXES;++i) {
            basis.ppr[i]=task.cfg->axis[i].ppr;
            basis.datum_md[i]=task.cfg->datum_md[i];
        }
        origin_valid=true;
    }
    task.active = false;
    task.last = "ready";
    Console_Print("DATUM state=ready rotate=%ld lift=%ld reach=%ld match=%u zone=%ld refs=%u\r\n",
                  (long)task.cfg->folded_rotate, (long)task.cfg->safe_lift,
                  (long)task.cfg->folded_reach, (unsigned)task.match,
                  (long)task.cfg->zone, task.refs);
    if (task.match && !RaceApp_FromPower(task.cfg))
        failed("check_config_or_busy");
}
