#include "fp_arm.h"
#include "axis_pack.h"
#include "motor_bus.h"
#include "recipe.h"
#include "robot_config.h"
#include "servo_pwm.h"
#include <string.h>

/* 步号、重发和失联由 FP 会话管理。这里一次只执行一个已经授权的动作。
 * 每次先等总线给出该轴的终态，或等舵机的实测动作时间过去，再推进配方。 */
typedef enum { IDLE, PREPARE, TRANSFER, FOLD, RADAR_IN } ArmJob;
typedef enum { ISSUE, WAIT_STOP, WAIT_AXIS, WAIT_SERVO } ArmPhase;
enum { PICK = 1, PLACE, RETRIEVE, STORE, STACK_UP, RETRACT };

static struct {
    const RaceConfig *cfg;
    Recipe recipe;
    ArmJob job;
    ArmPhase phase;
    unsigned index;
    uint32_t since;
    bool ready;
    const char *error;
    int32_t pos[ARM_AXES];
    uint8_t known;
} arm;

bool FpArm_Busy(void) { return arm.job != IDLE; }
const char *FpArm_Error(void) { return arm.error; }

static void fail(const char *error)
{
    if (arm.phase == WAIT_AXIS || arm.phase == WAIT_STOP) MotorBus_Abort();
    arm.job = IDLE;
    arm.ready = false;
    arm.error = error;
    /* 保持夹爪、料盘和雷达当前位置，失联时不主动松爪或收回。 */
    Servo_LockAll();
}

void FpArm_Cancel(void)
{
    if (FpArm_Busy()) fail("canceled");
    else {
        arm.ready = false;
        Servo_LockAll();
    }
}

static void append_radar(int32_t width)
{
    Recipe_Add(&arm.recipe, SET_SERVO);
    if (!arm.recipe.overflow) {
        Action *a = &arm.recipe.actions[arm.recipe.count - 1U];
        a->channel = SCANNER;
        a->value = width;
    }
}

bool FpArm_Prepare(const RaceConfig *cfg, uint32_t now)
{
    if (FpArm_Busy() || !MotorBus_Idle() || Servo_Busy()) return false;
    memset(&arm, 0, sizeof(arm));
    if (!cfg || cfg->chassis_only || RaceConfig_Check(cfg) ||
        cfg->servo[CLAW].port != PWM_CLAW + 1 || cfg->servo[TRAY].port != PWM_TRAY + 1 ||
        cfg->servo[SCANNER].port != PWM_RADAR + 1) {
        arm.error = "arm_config";
        return false;
    }
    arm.cfg = cfg;
    Recipe_Check(&arm.recipe);
    append_radar(cfg->scan_out_us);
    if (!MotorBus_CheckStopped(now)) {
        arm.error = "wheel_not_stopped";
        return false;
    }
    arm.job = PREPARE;
    arm.phase = WAIT_STOP;
    arm.since = now;
    return true;
}

/* slot 是车上料盘槽，ring 是场地环。FP4 中没有颜色和偏移量。
 * 树莓派确认目标后，使用已标定点执行一次完整的抓、搬、放。 */
static bool transfer(unsigned op, unsigned lap, unsigned slot, unsigned ring, Transfer *move)
{
    Location tray = {ONBOARD, (uint8_t)slot};
    Location field = {RAW, (uint8_t)ring};
    if (slot < 1U || slot > 3U) return false;
    if (op == PICK) {
        if (ring) return false;
        field.slot = 1;
    } else {
        if (ring < 1U || ring > 3U) return false;
        if (op == PLACE || op == RETRIEVE) field.place = PROCESS;
        else if (op == STORE && lap == 1U) field.place = STORAGE;
        else if (op == STACK_UP && lap == 2U) field.place = STACK;
        else return false;
    }
    if (op == PICK || op == RETRIEVE) {
        move->source = field;
        move->destination = tray;
    } else {
        move->source = tray;
        move->destination = field;
    }
    return true;
}

bool FpArm_Start(unsigned op, unsigned lap, unsigned slot, unsigned ring, uint32_t now)
{
    Transfer move;
    if (!arm.ready || FpArm_Busy() || !MotorBus_Idle() ||
        (lap != 1U && lap != 2U)) return false;
    Recipe_Reset(&arm.recipe);
    if (op == RETRACT) {
        const bool parked[ARM_AXES] = {false, false, false};
        if (slot || ring) return false;
        Recipe_Fold(&arm.recipe, arm.cfg, parked);
        arm.job = FOLD;
    } else {
        memset(&move, 0, sizeof(move));
        if (!transfer(op, lap, slot, ring, &move)) return false;
        Recipe_BlindTransfer(&arm.recipe, arm.cfg, &move, arm.cfg->park_each != 0);
        arm.job = TRANSFER;
    }
    if (arm.recipe.overflow || !arm.recipe.count) {
        fail("recipe");
        return false;
    }
    arm.index = 0;
    arm.phase = ISSUE;
    arm.since = now;
    return true;
}

/* FP3 停车也可能是短暂停留。只在操作者明确结束时收回雷达。 */
bool FpArm_RetractRadar(uint32_t now)
{
    if (!arm.ready || FpArm_Busy() || !MotorBus_Idle()) return false;
    Recipe_Reset(&arm.recipe);
    append_radar(arm.cfg->scan_in_us);
    arm.index = 0;
    arm.job = RADAR_IN;
    arm.phase = ISSUE;
    arm.since = now;
    return true;
}

static bool issue(const Action *a, uint32_t now)
{
    if (a->type == SET_SERVO && a->channel < SERVO_ROLES) {
        const ServoLimit *limit = &arm.cfg->servo[a->channel];
        PwmPort port = (PwmPort)(limit->port - 1);
        bool held;
        Servo_Configure(port, (uint16_t)limit->low, (uint16_t)limit->high);
        held = Servo_Hold(port, (uint16_t)a->value);
        Servo_LockAll();
        if (!held) return false;
        arm.phase = WAIT_SERVO;
    } else if ((a->type == READ_AXIS || a->type == MOVE_AXIS) && a->channel < ARM_AXES) {
        const AxisLimit *limit = &arm.cfg->axis[a->channel];
        ArmRequest r = {.action = ARM_READ};
        if (a->type == MOVE_AXIS &&
            (arm.known != 7U ||
             !RaceConfig_ArmSafeMove(arm.cfg, (ArmAxis)a->channel, a->value, arm.pos))) {
            fail("arm_collision");
            return false;
        }
        r.id = axis_id[WHEEL_COUNT + a->channel];
        if (a->type == MOVE_AXIS) r.action = ARM_TARGET;
        r.rpm = (uint16_t)limit->rpm;
        r.expected_ppr = (uint32_t)limit->ppr;
        r.lower = limit->min;
        r.upper = limit->max;
        r.target = a->value;
        if (!MotorBus_Arm(&r, now)) return false;
        arm.phase = WAIT_AXIS;
    } else return false;
    arm.since = now;
    return true;
}

static const char *axis_result(const Action *a, const MotorOutcome *out)
{
    const ArmReport *report = &out->arm;
    const ArmSample *sample = &report->sample;
    const RaceConfig *c = arm.cfg;
    bool reading = a->type == READ_AXIS;
    if (out->reason != MOTOR_ARM || report->id != axis_id[WHEEL_COUNT + a->channel] ||
        report->action != (reading ? ARM_READ : ARM_TARGET)) return "axis_fault";
    if (!out->ok || report->error != ARM_OK) {
        switch (report->error) {
        case ARM_LIMIT: case ARM_RANGE: case ARM_OVERSHOOT: return "axis_range";
        case ARM_UNREFERENCED: case ARM_CHANGED: return "need_zero";
        case ARM_STALLED: return "axis_stall";
        case ARM_ACK: return "axis_ack";
        case ARM_OFFLINE: return "axis_offline";
        case ARM_SPEED: return "axis_speed";
        default: return "axis_fault";
        }
    }
    if (!(report->valid & 1U)) return "need_zero";
    if (report->moving || sample->rpm || Arm_Health(sample) != ARM_OK) return "axis_fault";
    if ((sample->options & 0x84U) != 4U || sample->response != 1U ||
        sample->microsteps != ARM_MICROSTEPS ||
        sample->ppr != (uint32_t)c->axis[a->channel].ppr) return "arm_config";
    if (!RaceConfig_InRange(c, (ArmAxis)a->channel, report->relative)) return "axis_range";
    if (reading) {
        int32_t folded = a->channel == ARM_LIFT ? c->safe_lift :
                         a->channel == ARM_REACH ? c->folded_reach : c->folded_rotate;
        if (report->relative < folded - c->start_tolerance ||
            report->relative > folded + c->start_tolerance) return "not_folded";
    } else if (!(sample->flags & 2U)) return "axis_fault";
    arm.pos[a->channel] = report->relative;
    arm.known |= (uint8_t)(1U << a->channel);
    /* ARM_TARGET 的到位误差及连续静止样本已由 Arm_Observe 在总线任务核验。 */
    return NULL;
}

void FpArm_Poll(uint32_t now)
{
    MotorOutcome out;
    const Action *a;
    const char *error;
    if (!FpArm_Busy()) return;
    if (arm.phase == WAIT_STOP) {
        if (now - arm.since >= 1500U) { fail("wheel_not_stopped"); return; }
        if (!MotorBus_Result(&out)) return;
        if (!out.ok) { fail("wheel_not_stopped"); return; }
        arm.phase = ISSUE;
    }
    a = &arm.recipe.actions[arm.index];
    if (arm.phase == ISSUE) {
        if (!issue(a, now) && arm.job != IDLE) fail("dispatch");
        return;
    }
    if (arm.phase == WAIT_SERVO) {
        if (now - arm.since < (uint32_t)arm.cfg->servo[a->channel].wait_ms) return;
    } else {
        if (now - arm.since >= ARM_MAX_TRAVEL_MS + ARM_SETTLE_MS + 1500U) {
            fail("action_timeout");
            return;
        }
        MotorBus_Keep(now);
        if (!MotorBus_Result(&out)) return;
        error = axis_result(a, &out);
        if (error) { fail(error); return; }
    }
    arm.phase = ISSUE;
    if (++arm.index == arm.recipe.count) {
        arm.ready = arm.job != RADAR_IN;
        arm.job = IDLE;
    }
}
