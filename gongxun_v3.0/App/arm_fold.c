#include "arm_fold.h"
#include "axis_pack.h"
#include "console.h"
#include "motor_bus.h"
#include "robot_config.h"
#include <stddef.h>

/* 与比赛的收车动作一致。先到安全高度，再收伸缩轴，最后回转。 */
static const ArmAxis order[ARM_AXES] = {ARM_LIFT, ARM_REACH, ARM_ROTATE};
static struct {
    const RaceConfig *cfg;
    uint32_t kept, reported;
    uint16_t rpm;
    unsigned step, corrections;
    int32_t trim;
    bool moving, waiting, home;
} fold;

void ArmFold_Init(void) { fold.cfg = NULL; }
bool ArmFold_Busy(void) { return fold.cfg != NULL; }
bool ArmFold_Done(void) { return fold.step==ARM_AXES; }

static unsigned motor_id(void)
{
    return axis_id[WHEEL_COUNT + order[fold.step]];
}
unsigned ArmFold_Axis(void) { return fold.step<ARM_AXES ? motor_id() : 0U; }

static void report(const char *state, unsigned id, const char *reason)
{
    Console_Print("FOLD state=%s id=%u reason=%s\r\n", state, id, reason);
}

void ArmFold_Begin(const RaceConfig *cfg, uint16_t rpm, bool home, uint32_t now)
{
    fold.cfg = cfg;
    fold.rpm = rpm;
    fold.home = home;
    fold.step = 0;
    fold.trim=0;
    fold.corrections=0;
    fold.moving = fold.waiting = false;
    fold.kept = fold.reported = now;
    report("checking", motor_id(), "-");
}

void ArmFold_Keep(uint32_t now)
{
    if (now - fold.kept < MANUAL_LEASE_MS) {
        fold.kept = now;
        MotorBus_Keep(now);
    }
}

static void end(const char *state, const char *reason)
{
    if (fold.waiting) MotorBus_Abort();
    report(state, fold.step < ARM_AXES ? motor_id() : 0U, reason);
    fold.cfg = NULL;
}

void ArmFold_Cancel(void)
{
    if (ArmFold_Busy()) end("canceled", "canceled");
}

static ArmError check(const MotorOutcome *out, const ArmRequest *req, ArmAxis axis)
{
    const ArmReport *arm = &out->arm;
    const ArmSample *sample = &arm->sample;
    ArmError error;
    if (out->reason != MOTOR_ARM || arm->id != req->id || arm->action != req->action)
        return ARM_OFFLINE;
    if (arm->error != ARM_OK) return arm->error;
    if (!out->ok || sample->rpm) return ARM_MOVING;
    error = Arm_Health(sample);
    if (error != ARM_OK) return error;
    if ((sample->options & 0x84U) != 4U) return ARM_MODE;
    if (sample->response != 1U) return ARM_RESPONSE;
    if (sample->microsteps != ARM_MICROSTEPS || sample->ppr != req->expected_ppr)
        return ARM_CONFIG;
    if (!(arm->valid & 1U)) return ARM_UNREFERENCED;
    if (!RaceConfig_InRange(fold.cfg, axis, arm->relative)) return ARM_RANGE;
    if (!req->preview && !(sample->flags & 2U)) return ARM_MOVING;
    return ARM_OK;
}

void ArmFold_Poll(uint32_t now)
{
    ArmAxis axis;
    ArmRequest req = {.action = ARM_TARGET, .fold_target = true};
    MotorOutcome out;
    ArmError error;
    const RaceConfig *cfg = fold.cfg;
    if (!cfg) return;
    if (now - fold.kept >= MANUAL_LEASE_MS) { end("fault", "lease"); return; }

    axis = order[fold.step];
    if (cfg->road_mode) req.manual = cfg;
    req.preview = !fold.moving;
    req.read_absolute=fold.home;
    req.id = (uint8_t)motor_id();
    req.rpm = fold.rpm;
    req.expected_ppr = (uint32_t)cfg->axis[axis].ppr;
    req.lower = cfg->axis[axis].min;
    req.upper = cfg->axis[axis].max;
    req.target = axis == ARM_LIFT ? cfg->safe_lift :
                 axis == ARM_REACH ? cfg->folded_reach : cfg->folded_rotate;
    req.target+=fold.trim;
    if (!fold.waiting) {
        if (!MotorBus_Arm(&req, now)) { end("fault", "busy"); return; }
        fold.waiting = true;
        fold.reported = now;
        report(fold.moving ? "moving" : "checking", req.id, "-");
        return;
    }
    if (!MotorBus_Result(&out)) {
        if (now - fold.reported >= 350U) {
            fold.reported = now;
            report(fold.moving ? "moving" : "checking", req.id, "-");
        }
        return;
    }
    fold.waiting = false;
    error = check(&out, &req, axis);
    if (error != ARM_OK) { end("fault", Arm_ErrorName(error)); return; }
    if (fold.home && fold.moving) {
        const ArmReport *arm=&out.arm;
        if (!arm->has_absolute) { end("fault", "offline"); return; }
        int32_t park=axis==ARM_LIFT ? cfg->safe_lift : 0;
        int64_t residual=(int64_t)Arm_PhaseDelta(arm->absolute,cfg->datum_md[axis])*req.expected_ppr;
        if (cfg->boot_signs&(1U<<axis)) residual=-residual;
        residual-=(int64_t)park*360000;
        if (residual>80*360000L || residual< -80*360000L) {
            end("fault", "home_range");
            return;
        }
        int32_t pulses=(residual+(residual>=0 ? 180000 : -180000))/360000;
        if (residual>720000 || residual< -720000) {
            int32_t trim=arm->relative-park-pulses;
            if (fold.corrections<2 && pulses>=-12 && pulses<=12 && trim>=-16 && trim<=16) {
                fold.trim=trim;
                ++fold.corrections;
                return;
            }
        }
        Console_Print("FOLD residual id=%u pulses=%ld\r\n",req.id,(long)pulses);
        fold.trim=0;
        fold.corrections=0;
    }
    if (++fold.step < ARM_AXES) return;
    if (fold.moving) end("done", "-");
    else {
        fold.moving = true;
        fold.step = 0;
    }
}
