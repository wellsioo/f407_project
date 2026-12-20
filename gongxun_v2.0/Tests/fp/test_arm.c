/* 脱离实物核对 FP4 动作、实测等待、Emm 回执和终止。反馈由本文件模拟。 */
#include "fp_arm.h"
#include "axis_pack.h"
#include "motor_bus.h"
#include "servo_pwm.h"
#include "robot_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

const uint8_t axis_id[AXIS_COUNT] = ROBOT_AXIS_IDS;
static RaceConfig cfg;
static uint32_t tick, enqueued, held, wait_ms;
static MotorOutcome result;
static bool pending, silent;
static unsigned profile, writes, moves, reads, keeps, aborts;
static uint16_t low[PWM_COUNT], high[PWM_COUNT], output[PWM_COUNT];
static int32_t position[ARM_AXES];
static ToolPose pick, drop;

enum { GOOD, NO_REF, WRONG_PPR, BAD_STOP, STALLED, BAD_ID, NO_ARRIVAL, MOVING };

bool MotorBus_Idle(void) { return !pending; }
bool MotorBus_CheckStopped(uint32_t now)
{
    assert(now == tick && !pending);
    pending = true;
    enqueued = now;
    memset(&result, 0, sizeof(result));
    result.ok = profile != BAD_STOP;
    return true;
}

bool MotorBus_Arm(const ArmRequest *r, uint32_t now)
{
    unsigned i = r->id - 5U;
    ArmReport *a = &result.arm;
    assert(i < ARM_AXES && !pending && now == tick && Arm_Valid(r));
    assert(now - held >= wait_ms);
    assert(r->expected_ppr == (uint32_t)cfg.axis[i].ppr);
    assert(r->lower == cfg.axis[i].min && r->upper == cfg.axis[i].max);
    pending = true;
    enqueued = now;
    memset(&result, 0, sizeof(result));
    result.ok = true;
    result.reason = MOTOR_ARM;
    a->sample.flags = 0x303U;
    a->sample.microsteps = ARM_MICROSTEPS;
    a->sample.options = 6;
    a->sample.response = 1;
    a->sample.ppr = r->expected_ppr;
    a->valid = 1;
    a->action = r->action;
    a->id = r->id;
    if (r->action == ARM_READ) {
        ++reads;
        if (profile == NO_REF) a->valid = 0;
        if (profile == WRONG_PPR) a->sample.ppr *= 2;
        if (profile == BAD_ID) a->id = 7;
    } else {
        assert(r->action == ARM_TARGET);
        assert(output[PWM_CN13] == cfg.scan_out_us);
        if (i == ARM_ROTATE || i == ARM_REACH)
            assert(position[ARM_LIFT] == cfg.safe_lift);
        if (i == ARM_ROTATE) assert(position[ARM_REACH] == cfg.folded_reach);
        ++moves;
        if (profile == STALLED) { result.ok = false; a->error = ARM_STALLED; }
        if (profile == NO_ARRIVAL) a->sample.flags = 0x301U;
        if (profile == MOVING) a->moving = true;
        position[i] = r->target;
    }
    a->relative = position[i];
    return true;
}

bool MotorBus_Result(MotorOutcome *out)
{
    assert(pending);
    if (silent || tick - enqueued < 3U) return false;
    pending = false;
    *out = result;
    return true;
}

void MotorBus_Keep(uint32_t now) { assert(now == tick && pending); ++keeps; }
void MotorBus_Abort(void) { if (pending) ++aborts; pending = false; }

bool Servo_Busy(void) { return writes != 0; }
void Servo_LockAll(void)
{
    memset(low, 0, sizeof(low));
    memset(high, 0, sizeof(high));
}
void Servo_Configure(PwmPort port, uint16_t lower, uint16_t upper)
{
    assert(port < PWM_COUNT);
    low[port] = lower;
    high[port] = upper;
}
bool Servo_Hold(PwmPort port, uint16_t us)
{
    unsigned role = port == PWM_CN13 ? SCANNER : port == PWM_CN2 ? CLAW : TRAY;
    assert(!pending && reads == 3 && port != PWM_U17);
    assert(tick - held >= wait_ms);
    assert(low[port] && low[port] <= us && us <= high[port]);
    held = tick;
    wait_ms = (uint32_t)cfg.servo[role].wait_ms;
    if (role == CLAW) {
        ToolPose p;
        p.rotate = position[ARM_ROTATE];
        p.lift = position[ARM_LIFT];
        p.reach = position[ARM_REACH];
        if (us == cfg.closed_us) pick = p;
        else drop = p;
    }
    output[port] = us;
    ++writes;
    return true;
}

static void init(void)
{
    assert(!pending && !FpArm_Busy());
    RaceConfig_Default(&cfg);
    reads = writes = moves = keeps = aborts = wait_ms = 0;
    memset(output, 0, sizeof(output));
    memset(position, 0, sizeof(position));
    silent = false;
    profile = GOOD;
}

static void drain(const char *error)
{
    unsigned timeout = 13000;
    assert(FpArm_Busy());
    while (FpArm_Busy() && timeout--) FpArm_Poll(++tick);
    assert(!FpArm_Busy() && !pending);
    if (!error) {
        assert(!FpArm_Error());
        assert(tick - held >= wait_ms);
    } else if (!FpArm_Error() || strcmp(FpArm_Error(), error)) {
        fprintf(stderr, "profile=%u expected %s, got %s\n", profile, error,
                FpArm_Error() ? FpArm_Error() : "success");
        assert(0);
    }
}

static void prepare(void)
{
    init();
    assert(FpArm_Prepare(&cfg, tick));
    assert(!FpArm_Start(1, 1, 1, 0, tick));
    drain(NULL);
    assert(reads == 3 && !moves && writes == 1 && output[PWM_CN13] == cfg.scan_out_us);
}

static void pose_matches(ToolPose actual, unsigned id)
{
    assert(actual.rotate == cfg.pose[id].rotate);
    assert(actual.lift == cfg.pose[id].lift);
    assert(actual.reach == cfg.pose[id].reach);
}

static void transfers(void)
{
    unsigned lap, op;
    tick = UINT32_MAX - 200U;
    prepare();
    assert(!FpArm_Start(0, 1, 1, 1, tick) && !FpArm_Start(1, 0, 1, 0, tick));
    assert(!FpArm_Start(1, 1, 1, 1, tick) && !FpArm_Start(2, 1, 4, 1, tick));
    assert(!FpArm_Start(3, 1, 3, 0, tick) && !FpArm_Start(4, 2, 1, 1, tick));
    assert(!FpArm_Start(5, 1, 3, 3, tick) && !FpArm_Start(6, 2, 0, 2, tick));
    for (lap = 1; lap <= 2; ++lap) {
        for (op = 1; op <= 5; ++op) {
            unsigned slot;
            if ((lap == 2 && op == 4) || (lap == 1 && op == 5)) continue;
            for (slot = 1; slot <= 3; ++slot) {
                unsigned ring = op == 1 ? 0 : 1 + slot % 3;
                unsigned field = op == 1 ? RAW_POSE :
                    ((op == 4 ? STORE_1 : op == 5 ? STACK_1 : PROCESS_1) + ring - 1);
                unsigned tray = TRAY_1 + slot - 1;
                unsigned prior = moves;
                assert(FpArm_Start(op, lap, slot, ring, tick));
                assert(!FpArm_Start(op, lap, slot, ring, tick) && !FpArm_RetractRadar(tick));
                drain(NULL);
                assert(moves > prior && output[PWM_CN3] == cfg.tray_us[slot-1]);
                pose_matches(pick, op == 1 || op == 3 ? field : tray);
                pose_matches(drop, op == 1 || op == 3 ? tray : field);
                assert(position[ARM_LIFT] == cfg.safe_lift && position[ARM_REACH] == cfg.folded_reach);
                assert(output[PWM_CN2] == cfg.open_us && output[PWM_CN13] == cfg.scan_out_us);
            }
            if (op == 2) continue;
            assert(FpArm_Start(6, lap, 0, 0, tick));
            drain(NULL);
            assert(position[ARM_ROTATE] == cfg.folded_rotate);
            assert(output[PWM_CN13] == cfg.scan_out_us);
        }
    }
    assert(keeps && FpArm_RetractRadar(tick));
    drain(NULL);
    assert(output[PWM_CN13] == cfg.scan_in_us);
    assert(!FpArm_Start(1, 1, 1, 0, tick));
}

static void faults(void)
{
    unsigned p;
    const char *why[] = {NULL, "need_zero", "arm_config", "wheel_not_stopped",
                          "axis_stall", "axis_fault", "axis_fault", "axis_fault"};
    init();
    cfg.servo[SCANNER].port = 0;
    assert(!FpArm_Prepare(&cfg, tick));
    init();
    position[ARM_REACH] = cfg.folded_reach + cfg.start_tolerance + 1;
    assert(FpArm_Prepare(&cfg, tick));
    drain("not_folded");
    assert(!writes && !moves);
    for (p = NO_REF; p <= MOVING; ++p) {
        if (p == STALLED || p == NO_ARRIVAL || p == MOVING) {
            prepare();
            profile = p;
            assert(FpArm_Start(1, 1, 1, 0, tick));
            drain(why[p]);
            assert(moves == 1);
        } else {
            init();
            profile = p;
            assert(FpArm_Prepare(&cfg, tick));
            drain(why[p]);
            assert(!moves && !writes);
        }
        assert(!FpArm_Start(1, 1, 1, 0, tick));
    }
    prepare();
    silent = true;
    assert(FpArm_Start(1, 1, 1, 0, tick));
    drain("action_timeout");
    assert(aborts == 1);
    prepare();
    assert(FpArm_Start(1, 1, 1, 0, tick));
    while (!moves && FpArm_Busy()) FpArm_Poll(++tick);
    assert(pending);
    FpArm_Cancel();
    assert(!FpArm_Busy() && !pending && aborts == 1 && moves == 1);
    assert(!strcmp(FpArm_Error(), "canceled") && !FpArm_Start(1, 1, 1, 0, tick));
    assert(output[PWM_CN13] == cfg.scan_out_us && output[PWM_CN2] == cfg.open_us);
}

int main(void)
{
    transfers();
    faults();
    puts("PASS FP4: 30 operations, 13 poses, Emm feedback, PB4/5/6, stale/moving/cancel protections");
    return 0;
}
