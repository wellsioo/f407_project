/* 操作员把三轴对齐到实测收车标记后上电。没有传感器验证物理对齐。
 * 不写驱动器零点。无雷达工作台允许已标定的单圈上电定位。 */
#include "fixed_start.h"
#include "axis_pack.h"
#include "motor_bus.h"
#include "race_app.h"
#include "console.h"
#include <string.h>

static struct {
    const RaceConfig *cfg;
    ArmTeaching points[ARM_AXES];
    uint32_t began, next;
    unsigned sample, failed_axis, wheel;
    const char *last;
    bool active, waiting, power, match, rotating;
} task;

static int32_t wheel_zero[WHEEL_COUNT];
static uint8_t wheel_mask;
static ArmTeaching origin[ARM_AXES];
static struct {
    int32_t offset[ARM_AXES], ppr[ARM_AXES], drive_x[ARM_AXES];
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
bool FixedStart_Restore(const RaceConfig *cfg)
{
    if (!origin_valid || task.active || basis.offset[0]!=cfg->folded_rotate ||
        basis.offset[1]!=cfg->safe_lift || basis.offset[2]!=cfg->folded_reach) return false;
    for (unsigned i=0; i<ARM_AXES; ++i)
        if (basis.ppr[i]!=cfg->axis[i].ppr || basis.drive_x[i]!=cfg->drive_x[i+4]) return false;
    /* 保留原零点，下次采样核对驱动配置和全局行程。 */
    return MotorBus_References(origin);
}
bool FixedStart_Busy(void) { return task.active; }
const char *FixedStart_Last(void) { return task.last ? task.last : "idle"; }
unsigned FixedStart_Axis(void) { return task.failed_axis; }
bool FixedStart_Failed(void) { return task.failed_axis != 0; }

bool FixedStart_Begin(const RaceConfig *cfg, bool power, bool match, uint32_t now)
{
    if (task.active || !MotorBus_References(NULL)) return false;
    memset(&task, 0, sizeof(task));
    task.active = true;
    task.last = "checking";
    task.cfg = cfg;
    task.power = power;
    task.match = match;
    task.began = now;
    task.next = now + (power ? (cfg->road_mode ? 6U : 1500U) : 0U);
    Console_Print("DATUM state=checking match=%u\r\n", (unsigned)match);
    return true;
}

static void failed(const char *why)
{
    task.active = false;
    task.last = why;
    if (strcmp(why, "canceled")) task.failed_axis = axis_id[WHEEL_COUNT + task.sample % ARM_AXES];
    Console_Print("ERR DATUM id=%u reason=%s\r\n", task.failed_axis, why);
}

void FixedStart_Cancel(void)
{
    if (task.active) { MotorBus_Stop(); failed("canceled"); }
}

static const char *sample_axis(const MotorOutcome *out, unsigned axis)
{
    const RaceConfig *c = task.cfg;
    const AxisLimit *limit = &c->axis[axis];
    const ArmSample *s = &out->arm.sample;
    ArmTeaching point;
    int32_t offset = axis == ARM_ROTATE ? c->folded_rotate :
                     axis == ARM_LIFT ? c->safe_lift : c->folded_reach;
    ArmError error;
    if (!out->ok || out->reason != MOTOR_ARM || out->arm.action != ARM_READ ||
        out->arm.id != axis_id[WHEEL_COUNT+axis]) return "axis_offline";
    if (axis==ARM_ROTATE && c->road_mode && task.power && c->boot_rpm) {
        if (!out->arm.has_absolute) return "no_absolute";
        int32_t md=(int32_t)(((uint64_t)out->arm.absolute*360000U+32768U)/65536U);
        int32_t diff=(md-c->boot_md+540000)%360000-180000;
        if (diff==-180000) return "ambiguous_half_turn";
        int64_t scaled=(int64_t)diff*limit->ppr*c->encoder_sign;
        offset+=(int32_t)((scaled+(scaled<0 ? -180000 : 180000))/360000);
    }
    error = Arm_Reference(s, (uint32_t)limit->ppr, offset, limit->min, limit->max, &point);
    if (error == ARM_MOVING) return "axis_moving";
    if (error != ARM_OK) return "arm_config";
    if (task.sample >= ARM_AXES) {
        /* 第二次采样跨过其余两轴。两次间漂移不超过两个驱动脉冲。 */
        int64_t drift = (int64_t)s->position - task.points[axis].last;
        if (drift * limit->ppr > 2*65536 || drift * limit->ppr < -2*65536 ||
            point.options != task.points[axis].options) return "axis_moving";
    }
    task.points[axis] = point;
    return NULL;
}

void FixedStart_Poll(uint32_t now)
{
    MotorOutcome out;
    unsigned axis;
    if (!task.active) return;
    if (task.rotating) {
        MotorBus_Keep(now);
        if (!MotorBus_Result(&out)) return;
        if (!out.ok || out.reason!=MOTOR_ARM || out.arm.action!=ARM_TARGET ||
            out.arm.id!=5 || !out.arm.has_absolute) { failed("boot_rotation"); return; }
        int32_t md=(int32_t)(((uint64_t)out.arm.absolute*360000U+32768U)/65536U);
        int32_t diff=(md-task.cfg->boot_md+540000)%360000-180000;
        if (diff>1000 || diff< -1000) { failed("boot_angle"); return; }
        task.points[0].last=out.arm.sample.position;
        task.rotating=false;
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
        ArmRequest read = {.action = ARM_READ};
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
    if (++task.sample < 2U*ARM_AXES) {
        if (task.sample == ARM_AXES) task.next = now + 160U;
        return;
    }
    if (!MotorBus_References(task.points)) { failed("busy"); return; }
    if (task.power && task.cfg->road_mode && task.cfg->boot_rpm) {
        const AxisLimit *a=&task.cfg->axis[0];
        ArmRequest rotate={.action=ARM_TARGET,.id=5,.rpm=(uint16_t)task.cfg->boot_rpm,
            .expected_ppr=(uint32_t)a->ppr,.lower=a->min,.upper=a->max,
            .target=task.cfg->folded_rotate,.manual=task.cfg};
        if (!MotorBus_Arm(&rotate,now)) { failed("boot_busy"); return; }
        task.rotating=true;
        return;
    }
ready:
    if (task.cfg->road_mode && (task.power || !origin_valid)) {
        memcpy(origin,task.points,sizeof(origin));
        for (unsigned i=0; i<ARM_AXES; ++i) origin[i].settle=true;
        basis.offset[0]=task.cfg->folded_rotate;
        basis.offset[1]=task.cfg->safe_lift;
        basis.offset[2]=task.cfg->folded_reach;
        for (unsigned i=0;i<ARM_AXES;++i) {
            basis.ppr[i]=task.cfg->axis[i].ppr;
            basis.drive_x[i]=task.cfg->drive_x[i+4];
        }
        origin_valid=true;
    }
    task.active = false;
    task.last = "ready";
    Console_Print("DATUM state=ready rotate=%ld lift=%ld reach=%ld match=%u zone=%ld\r\n",
                  (long)task.cfg->folded_rotate, (long)task.cfg->safe_lift,
                  (long)task.cfg->folded_reach, (unsigned)task.match,
                  (long)task.cfg->zone);
    if (task.match && !RaceApp_FromPower(task.cfg))
        failed("check_config_or_busy");
}
