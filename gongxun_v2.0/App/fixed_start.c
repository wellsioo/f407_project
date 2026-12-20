/* 操作员把三轴对齐到实测收车标记后上电。没有传感器验证物理对齐。
 * 用本次编码器读数建立相对坐标，绝不执行寻挡、回零运动或写驱动器零点。 */
#include "fixed_start.h"
#include "axis_pack.h"
#include "motor_bus.h"
#include "race_app.h"
#include "board.h"
#include "console.h"
#include <string.h>

static struct {
    const RaceConfig *cfg;
    ArmTeaching points[ARM_AXES];
    uint32_t began, next;
    unsigned sample, failed_axis;
    const char *last;
    bool active, waiting, power, match;
} task;

void FixedStart_Init(void) { memset(&task, 0, sizeof(task)); }
bool FixedStart_Busy(void) { return task.active; }
const char *FixedStart_Last(void) { return task.last ? task.last : "idle"; }
unsigned FixedStart_Axis(void) { return task.failed_axis; }
bool FixedStart_Failed(void) { return task.failed_axis != 0; }

bool FixedStart_Begin(const RaceConfig *cfg, bool power, bool match, uint32_t now)
{
    uint8_t keys = Board_ReadKeys();
    if (task.active || keys || !MotorBus_References(NULL)) return false;
    memset(&task, 0, sizeof(task));
    task.active = true;
    task.last = "checking";
    task.cfg = cfg;
    task.power = power;
    task.match = match;
    task.began = now;
    task.next = now + (power ? 1500U : 0U);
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
    if (task.active) failed("canceled");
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
    uint8_t keys;
    if (!task.active) return;
    keys = Board_ReadKeys();
    if (keys) { FixedStart_Cancel(); return; }
    if (now - task.began >= (task.power ? 15000U : 4000U)) { failed("axis_offline"); return; }
    if ((int32_t)(now-task.next) < 0) return;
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
    task.active = false;
    task.last = "ready";
    Console_Print("DATUM state=ready rotate=%ld lift=%ld reach=%ld match=%u zone=%ld\r\n",
                  (long)task.cfg->folded_rotate, (long)task.cfg->safe_lift,
                  (long)task.cfg->folded_reach, (unsigned)task.match,
                  (long)task.cfg->zone);
    if (task.match && !RaceApp_FromPower(task.cfg))
        failed("check_config_or_busy");
}
