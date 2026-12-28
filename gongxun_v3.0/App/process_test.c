#include "process_test.h"
#include "console.h"
#include "motor_bus.h"
#include "pi_link.h"
#include "robot_config.h"
#include "servo_pwm.h"
#include "vision_gate.h"
#include <stdlib.h>
#include <string.h>

enum { STAGE_VIEW=1, STAGE_ALIGN, STAGE_PICK, STAGE_RETURN, STAGE_DROP, STAGE_VERIFY };
enum { READ_SETTLE_MS=500, READ_SETTLE_PULSES=2, RECOVERY_PULSES=64, ROTATE_ACCEPT_PULSES=30 };
typedef enum { WAIT_NONE, WAIT_WHEELS, WAIT_ARM, WAIT_PWM, WAIT_VISION } WaitKind;

static struct {
    RaceConfig cfg;
    RaceConfig limits; /* 不受临时目标和纠偏影响的已下发配置 */
    ProcessTestSetup setup;
    Action actions[12];
    RaceOrder watch;
    Alignment align, verify, recheck;
    unsigned count, index, step, next, verified_axes;
    uint32_t id, kept, started, vision_at, next_frame;
    int32_t target[ARM_AXES], actual[ARM_AXES];
    unsigned settled_rechecks[ARM_AXES];
    unsigned recovered_moves[ARM_AXES];
    unsigned recovery_axis;
    int32_t accepted_rotate_error;
    uint32_t settle_started;
    int32_t settle_position;
    bool settling, settle_sample;
    bool recovery_read, recovery_used, recovery_accept;
    bool active, working, pi_open, vision_requested, more_travel;
    WaitKind waiting;
    const char *state, *phase, *reason;
} test;
static uint32_t session_id;
static uint32_t vision_ticket = 0x40000000U;

bool ProcessTest_Active(void) { return test.active; }

void ProcessTest_PcLine(const char *line, uint32_t now)
{
    if (test.active && test.working && test.setup.kind==TEST_PC2 &&
        test.waiting==WAIT_VISION && test.vision_requested && now-test.kept<1000U)
        PiLink_PcLine(line,now);
}

void ProcessTest_ArmProgress(const ArmReport *report)
{
    if (test.active && test.waiting==WAIT_ARM && report->moving && (report->valid & 1U) &&
        report->action==ARM_TARGET && test.actions[test.index].type==MOVE_AXIS &&
        report->id==5U+test.actions[test.index].channel) {
        test.actual[report->id-5U]=report->relative;
    }
}

void ProcessTest_Report(void)
{
    Console_Print("DROP state=%s id=%lu step=%u next=%u phase=%s reason=%s mask=%u "
                  "t5=%ld t6=%ld t7=%ld p5=%ld p6=%ld p7=%ld s5=%u s6=%u s7=%u r5=%u r7=%u e5=%ld\r\n",
                  test.state ? test.state : "idle", (unsigned long)test.id, test.step, test.next,
                  test.phase ? test.phase : "-", test.reason ? test.reason : "-", test.verified_axes,
                  (long)test.target[ARM_ROTATE], (long)test.target[ARM_LIFT], (long)test.target[ARM_REACH],
                  (long)test.actual[ARM_ROTATE], (long)test.actual[ARM_LIFT], (long)test.actual[ARM_REACH],
                  test.settled_rechecks[ARM_ROTATE], test.settled_rechecks[ARM_LIFT],
                  test.settled_rechecks[ARM_REACH], test.recovered_moves[ARM_ROTATE],
                  test.recovered_moves[ARM_REACH], (long)test.accepted_rotate_error);
}

static void end(const char *state, const char *reason)
{
    if (test.waiting == WAIT_ARM || test.waiting == WAIT_WHEELS) MotorBus_Abort();
    if (test.pi_open) PiLink_Cancel();
    Servo_LockAll();
    test.active = test.working = false;
    test.waiting = WAIT_NONE;
    test.next = 0;
    test.state = state;
    test.reason = reason;
    /* 取消不会松爪。若夹有物料，可先托住，再用现有舵机入口释放。 */
    ProcessTest_Report();
}

void ProcessTest_Stop(void)
{
    if (test.active) end("canceled", "canceled");
    else ProcessTest_Report();
}

static bool valid_pose(const RaceConfig *c, ToolPose p)
{
    return RaceConfig_InRange(c,ARM_ROTATE,p.rotate) &&
           RaceConfig_InRange(c,ARM_LIFT,p.lift) &&
           RaceConfig_InRange(c,ARM_REACH,p.reach) &&
           (c->safe_lift-p.lift)*c->lift_sign > 0 &&
           (p.reach-c->folded_reach)*c->reach_sign >= 0;
}

static Action watch_target(ActionType type)
{
    const TransferTest mode=test.setup.kind;
    bool returning=mode==TEST_RAW || mode==TEST_RETURN;
    Place site=mode==TEST_RAW ? RAW : mode==TEST_STORE ? STORAGE : mode==TEST_STACK ? STACK : PROCESS;
    Action a = {.type=type,.where={site,site==RAW ? 1 : test.setup.station}};
    if (type==VERIFY_DROP && returning) a.where=(Location){ONBOARD,test.setup.slot};
    if (type!=AIM || returning || mode==TEST_STACK) a.color = test.setup.color;
    return a;
}

static void add(Action a)
{
    /* 最长一步是三轴预检加八个取料动作。纠偏最多三个轴动作加一次观察。 */
    test.actions[test.count++] = a;
}

static void axis(ActionType type, ArmAxis id, int32_t value)
{
    Action a = {.type=type,.channel=(uint8_t)id,.value=value};
    add(a);
}

static void motor(ArmAxis id, int32_t value) { axis(MOVE_AXIS,id,value); }

static void servo(ServoRole role, int32_t value)
{
    Action a = {.type=SET_SERVO,.channel=(uint8_t)role,.value=value};
    add(a);
}

static void over_ring(bool corrected)
{
    motor(ARM_ROTATE,test.setup.ring.rotate+(corrected ? test.align.rotate : 0));
    motor(ARM_REACH,test.setup.ring.reach+(corrected ? test.align.reach : 0));
}

/* 从场上往车槽搬运。人工在第 2 步看完可停留任意时长，
 * 第 3 步必须重新确认目标仍在，不能凭上次看到的物料下爪。 */
static void pickup_step(unsigned step)
{
    const RaceConfig *c=&test.cfg;
    switch (step) {
    case STAGE_VIEW:
        servo(CLAW,c->open_us);
        over_ring(false);
        break;
    case STAGE_ALIGN:
        add(watch_target(AIM));
        break;
    case STAGE_PICK:
        add(watch_target(CHECK_SLOT));
        motor(ARM_LIFT,test.setup.ring.lift);
        servo(CLAW,c->closed_us);
        motor(ARM_LIFT,c->safe_lift);
        motor(ARM_REACH,c->folded_reach);
        break;
    case STAGE_RETURN:
        servo(TRAY,c->tray_us[test.setup.slot-1]);
        motor(ARM_ROTATE,test.setup.tray.rotate);
        motor(ARM_REACH,test.setup.tray.reach);
        break;
    case STAGE_DROP:
        motor(ARM_LIFT,test.setup.tray.lift);
        servo(CLAW,c->open_us);
        motor(ARM_LIFT,c->safe_lift);
        break;
    case STAGE_VERIFY:
        add(watch_target(VERIFY_DROP));
        motor(ARM_REACH,c->folded_reach);
        motor(ARM_ROTATE,c->folded_rotate);
        break;
    }
}

static void build_step(unsigned step)
{
    const RaceConfig *c = &test.cfg;
    if (step) {
        /* 每个按钮都可能隔很久才按下，重新读取三轴确认姿态仍在上一步位置。 */
        for (unsigned i=0;i<ARM_AXES;++i)
            axis(READ_AXIS,(ArmAxis)i,test.actual[i]);
        if (test.setup.kind==TEST_RAW || test.setup.kind==TEST_RETURN) {
            pickup_step(step);
            return;
        }
    }
    switch (step) {
    case 0:
        axis(READ_AXIS,ARM_ROTATE,c->folded_rotate);
        axis(READ_AXIS,ARM_LIFT,c->safe_lift);
        axis(READ_AXIS,ARM_REACH,c->folded_reach);
        break;
    case STAGE_VIEW:
        servo(CLAW,c->open_us);
        over_ring(false);
        break;
    case STAGE_ALIGN:
        if (test.setup.kind!=TEST_FIXED) add(watch_target(AIM));
        break;
    case STAGE_PICK:
        motor(ARM_REACH,c->folded_reach);
        if (test.setup.kind!=TEST_PC2) servo(TRAY,c->tray_us[test.setup.slot-1]);
        motor(ARM_ROTATE,test.setup.tray.rotate);
        motor(ARM_REACH,test.setup.tray.reach);
        motor(ARM_LIFT,test.setup.tray.lift);
        servo(CLAW,c->closed_us);
        motor(ARM_LIFT,c->safe_lift);
        motor(ARM_REACH,c->folded_reach);
        break;
    case STAGE_RETURN:
        over_ring(true);
        break;
    case STAGE_DROP:
        motor(ARM_LIFT,test.setup.ring.lift);
        servo(CLAW,c->open_us);
        motor(ARM_LIFT,c->safe_lift);
        break;
    case STAGE_VERIFY:
        if (test.setup.kind!=TEST_FIXED) add(watch_target(VERIFY_DROP));
        motor(ARM_REACH,c->folded_reach);
        motor(ARM_ROTATE,c->folded_rotate);
        break;
    }
}

static bool start_step(unsigned step, uint32_t now)
{
    if (!MotorBus_CheckStopped(now)) return false;
    test.working = true;
    test.state = "working";
    test.phase = "wheels";
    test.step = step;
    test.count = test.index = 0;
    test.recovery_read = test.recovery_used = test.recovery_accept = false;
    test.kept = now;
    test.waiting = WAIT_WHEELS;
    build_step(step);
    ProcessTest_Report();
    return true;
}

const char *ProcessTest_Begin(const RaceConfig *cfg, const ProcessTestSetup *setup, uint32_t now)
{
    const char *error;
    if (test.active || !MotorBus_Idle() || Servo_TimedBusy()) return "busy";
    if (!Servo_RadarClear((uint16_t)cfg->scan_in_us,(uint32_t)cfg->servo[SCANNER].wait_ms))
        return "radar_extended";
    if ((unsigned)setup->kind>TEST_PC2 || setup->slot<1 || setup->slot>3 || setup->station<1 || setup->station>3 ||
        setup->color<1 || setup->color>6)
        return "args";
    for (unsigned i=0;i<ARM_AXES;++i)
        if (setup->rpm[i]<ARM_MIN_RPM || setup->rpm[i]>ARM_PROCESS_MAX_RPM) return "args";
    error = RaceConfig_CheckBench(cfg);
    if (error) return error;
    if (!cfg->servo[CLAW].port || !cfg->servo[TRAY].port) return "wiring";
    if (setup->kind==TEST_PC2) {
        uint16_t pulses[PWM_COUNT];
        if (setup->slot!=2 || cfg->servo[CLAW].port!=PWM_CLAW+1 ||
            cfg->servo[TRAY].port!=PWM_TRAY+1) return "pc_slot";
        if (Servo_Readback(pulses) & (1U<<PWM_TRAY)) return "tray_active";
    }
    if (!valid_pose(cfg,setup->tray) || !valid_pose(cfg,setup->ring)) return "pose_range";
    /* 仅检查本次涉及的两个舵机、视觉及两个目标。未标定的其它站点不阻塞分步调试。 */
    const ServoLimit *claw = &cfg->servo[CLAW], *tray = &cfg->servo[TRAY];
    int32_t us = cfg->tray_us[setup->slot-1];
    if (cfg->open_us < claw->low || cfg->open_us > claw->high ||
        cfg->closed_us < claw->low || cfg->closed_us > claw->high ||
        cfg->open_us == cfg->closed_us) return "claw";
    if (us < tray->low || us > tray->high) return "tray";
    if (setup->kind!=TEST_FIXED && cfg->rotate_x100 * cfg->reach_y100 == cfg->rotate_y100 * cfg->reach_x100)
        return "camera_matrix";
    if ((setup->tray.lift - RaceConfig_TrayFloor(cfg)) * cfg->lift_sign < 0 ||
        (setup->tray.lift - RaceConfig_LiftFloor(cfg,setup->tray.rotate,setup->tray.reach)) * cfg->lift_sign < 0 ||
        (setup->ring.lift - RaceConfig_LiftFloor(cfg,setup->ring.rotate,setup->ring.reach)) * cfg->lift_sign < 0)
        return "arm_collision";
    memset(&test,0,sizeof(test));
    test.limits = *cfg;
    test.cfg = *cfg;
    test.setup = *setup;
    /* 视觉换算以临时环位为基准，防碰撞只读 limits。 */
    Action target=watch_target(AIM);
    test.cfg.pose[Recipe_Pose(target.where)] = setup->ring;
    if (++session_id == 0) ++session_id;
    test.id = session_id;
    if (!start_step(0,now)) return "busy";
    for (unsigned i=0;i<2;++i) {
        if (setup->kind==TEST_PC2 && i==TRAY) continue;
        const ServoLimit *s = &cfg->servo[i];
        Servo_Configure((PwmPort)(s->port-1),(uint16_t)s->low,(uint16_t)s->high);
    }
    test.active = true;
    return NULL;
}

bool ProcessTest_Keep(uint32_t id, uint32_t now)
{
    if (!test.active || id != test.id || now-test.kept>=1000U) return false;
    test.kept = now;
    if (test.waiting == WAIT_ARM) MotorBus_Keep(now);
    return true;
}

bool ProcessTest_Step(uint32_t id, unsigned step, uint32_t now)
{
    return test.active && id==test.id && !test.working && step==test.next &&
           step>=STAGE_VIEW && step<=STAGE_VERIFY && now-test.kept<1000U &&
           start_step(step,now);
}

static bool issue_arm(const Action *a, uint32_t now)
{
    const RaceConfig *c = &test.cfg;
    const unsigned i = a->channel;
    ArmRequest r = {.action=a->type == READ_AXIS ? ARM_READ : ARM_TARGET,
                    .id=(uint8_t)(5+i),.rpm=test.recovery_used ? ARM_MIN_RPM : test.setup.rpm[i],
                    .target=a->value,
                    .lower=c->axis[i].min,.upper=c->axis[i].max,
                    .expected_ppr=(uint32_t)c->axis[i].ppr};
    test.more_travel = false;
    if (a->type == MOVE_AXIS) {
        if (test.verified_axes != 7U ||
            !RaceConfig_ArmSafeMove(&test.limits, (ArmAxis)i, a->value, test.actual)) {
            end("fault", "arm_collision");
            return false;
        }
        /* 保持用户设定的低速。长行程分成多次经编码器确认的位移。 */
        int32_t limit = (int32_t)((uint64_t)(ARM_MAX_TRAVEL_MS-500U)*r.expected_ppr*r.rpm/60000U);
        int32_t delta = a->value-test.actual[i];
        if (labs(delta)>limit) {
            r.target = test.actual[i]+(delta<0 ? -limit : limit);
            test.more_travel = true;
        }
    }
    if (!MotorBus_Arm(&r,now)) {
        end("fault", "axis_busy");
        return false;
    }
    if (a->type == MOVE_AXIS || !test.step) test.target[i] = a->value;
    test.waiting = WAIT_ARM;
    test.phase = test.recovery_used ? "recover" :
                 a->type == READ_AXIS ? (test.settling ? "settle" : "read") : "axis";
    ProcessTest_Report();
    return true;
}

static const char *check_arm(const MotorOutcome *out, const Action *a)
{
    const ArmReport *r = &out->arm;
    const unsigned i = a->channel;
    if (out->reason != MOTOR_ARM || r->id != 5+i) return "drive_feedback";
    if (r->error != ARM_OK) return Arm_ErrorName(r->error);
    if (!(r->valid & 1U)) return "need_zero";
    test.actual[i] = r->relative;
    if (!out->ok) return "drive_feedback";
    ArmError error = Arm_Health(&r->sample);
    if (error != ARM_OK) return Arm_ErrorName(error);
    if (r->sample.ppr != (uint32_t)test.cfg.axis[i].ppr) return "axis_config";
    if (!RaceConfig_InRange(&test.cfg,(ArmAxis)i,r->relative)) return "pose_range";
    if (a->type == READ_AXIS && labs(r->relative-a->value)>test.cfg.start_tolerance)
        return test.step ? "arm_changed" : "not_folded";
    return r->sample.rpm ? "axis_moving" : NULL;
}

static bool issue_recovery_read(uint32_t now)
{
    Action read = {.type=READ_AXIS,.channel=(uint8_t)test.recovery_axis};
    (void)issue_arm(&read,now);
    return true;
}

/* 只在水平定位的最后一段尝试一次。先复读三轴，再做正常防撞检查。 */
static bool recover_position(const MotorOutcome *out, const Action *a, uint32_t now)
{
    if (a->type!=MOVE_AXIS || a->channel==ARM_LIFT) return false;
    if (test.recovery_read) {
        unsigned i = test.recovery_axis;
        Action read = {.type=i==a->channel ? MOVE_AXIS : READ_AXIS,
                       .channel=(uint8_t)i,.value=test.actual[i]};
        if (check_arm(out,&read)) {
            end("fault","position_recovery");
            return true;
        }
        if (test.recovery_accept && i==ARM_ROTATE &&
            (labs(test.actual[i]-a->value)>ROTATE_ACCEPT_PULSES ||
             (!test.recovery_used && labs(test.actual[i]-read.value)>READ_SETTLE_PULSES))) {
            end("fault","position_recovery");
            return true;
        }
        if (test.recovery_accept && !test.recovery_used) {
            test.recovery_read = test.recovery_accept = false;
            int32_t residual = test.actual[i]-a->value;
            if (labs(residual)>labs(test.accepted_rotate_error))
                test.accepted_rotate_error = residual;
            return false;
        }
        if (++test.recovery_axis<ARM_AXES) return issue_recovery_read(now);
        test.recovery_read = false;
        if (labs(test.actual[a->channel]-a->value)>RECOVERY_PULSES ||
            (test.actual[ARM_LIFT]-test.cfg.safe_lift)*test.cfg.lift_sign < -test.cfg.start_tolerance) {
            end("fault","position_recovery");
            return true;
        }
        if (test.recovery_accept) {
            test.recovery_used = false;
            test.recovery_read = true;
            test.recovery_axis = ARM_ROTATE;
            return issue_recovery_read(now);
        }
        (void)issue_arm(a,now);
        return true;
    }
    if (test.more_travel || out->reason!=MOTOR_ARM ||
        out->arm.id!=5U+a->channel ||
        (out->arm.error!=ARM_TIMEOUT && out->arm.error!=ARM_STALLED)) return false;
    if (test.recovery_used && a->channel!=ARM_ROTATE) return false;
    test.recovery_accept = test.recovery_used;
    test.recovery_used = test.recovery_read = true;
    test.recovery_axis = 0;
    return issue_recovery_read(now);
}

/* 只重读，不给电机发位移。原姿态、软限位和故障检查每次仍然执行。 */
static bool await_arm_read(const MotorOutcome *out, const Action *a, const char *error, uint32_t now)
{
    bool moving = error && !strcmp(error,"axis_moving");
    if (a->type != READ_AXIS || (error && !moving) || (!moving && !test.settling)) return false;
    if (!test.settling) {
        test.settling = true;
        test.settle_started = now;
        test.settle_sample = false;
    }
    int32_t position = out->arm.relative;
    if (!moving && test.settle_sample && labs(position-test.settle_position)<=READ_SETTLE_PULSES &&
        now-test.settle_started<=READ_SETTLE_MS) {
        ++test.settled_rechecks[a->channel];
        test.settling = false;
        return false;
    }
    if (now-test.settle_started>=READ_SETTLE_MS) {
        end("fault","axis_moving");
        return true;
    }
    test.settle_sample = !moving;
    test.settle_position = position;
    (void)issue_arm(a,now);
    return true;
}

static void begin_vision(const Action *a, uint32_t now)
{
    if (a->type==CHECK_SLOT) {
        test.recheck.seen=test.align.seen;
        test.recheck.last_frame=test.align.last_frame;
    }
    if (!test.pi_open) {
        if (test.setup.kind==TEST_PC2) {
            PiLink_OpenPc();
            test.pi_open = true;
        } else test.pi_open = PiLink_Open((uint32_t)test.cfg.pi_baud,now);
        if (!test.pi_open) { end("fault","pi_uart"); return; }
    }
    test.waiting = WAIT_VISION;
    test.vision_requested = false;
    if (!test.align.retries || a->type!=AIM) test.vision_at=now;
    test.next_frame=now;
    test.watch.action = *a;
    test.phase = a->type == AIM ? "align" : a->type==CHECK_SLOT ? "recheck" : "verify";
    ProcessTest_Report();
}

static bool poll_vision(uint32_t now)
{
    RaceReply reply;
    const Action a = test.watch.action;
    Alignment *align = a.type==AIM ? &test.align : a.type==CHECK_SLOT ? &test.recheck : &test.verify;
    uint32_t limit=(uint32_t)(a.where.place==RAW && a.type==AIM ? test.cfg.seek_ms : test.cfg.vision_ms);
    if (now-test.vision_at >= limit) {
        end("fault","vision_timeout");
        return false;
    }
    if (!test.vision_requested && (int32_t)(now-test.next_frame)>=0) {
        test.watch.ticket = ++vision_ticket;
        test.vision_requested = PiLink_Probe(&test.watch,test.cfg.zone,now);
    }
    if (!test.vision_requested || !PiLink_Reply(&reply)) return false;
    if (reply.error) { end("fault",reply.error); return false; }
    test.vision_requested = false;
    test.next_frame = now+45U;
    int32_t last_rotate = align->rotate;
    FrameCheck check = VisionGate_Check(align,&test.cfg,&a,&reply.image);
    ImageDecision decision = VisionGate_Update(align,&test.cfg,&a,&reply.image,check,false);
    Console_Print("DROPVISION step=%u ring=%u got=%u color=%u dx=%d dy=%d "
                  "confidence=%u good=%u need=%ld check=%s rot=%ld reach=%ld frame=%lu age=%lu id=%lu place=%s\r\n",
                  test.step,a.where.slot,reply.image.slot,reply.image.color,
                  reply.image.dx,reply.image.dy,reply.image.confidence,
                  decision==IMAGE_READY ? (unsigned)test.cfg.stable_frames : align->consecutive,
                  (long)test.cfg.stable_frames,VisionGate_Name(check),
                  (long)test.align.rotate,(long)test.align.reach,
                  (unsigned long)reply.image.frame,(unsigned long)reply.image.age_ms,
                  (unsigned long)test.id,Match_PlaceName(a.where.place));
    if (decision == IMAGE_UNSAFE) { end("fault","vision_limit"); return false; }
    if (decision == IMAGE_READY) {
        if (a.type == AIM && (test.setup.ring.lift - RaceConfig_LiftFloor(&test.limits,
                test.setup.ring.rotate + align->rotate, test.setup.ring.reach + align->reach))
                * test.limits.lift_sign < 0) {
            end("fault","arm_collision");
            return false;
        }
        PiLink_Cancel();
        /* 下探前在本轮采样内完成确认，不允许用过期的稳定判定重新入队。 */
        if (a.type==CHECK_SLOT && reply.image.age_ms>=(uint32_t)test.cfg.age_ms) {
            end("fault","vision_timeout");
            return false;
        }
        return true;
    }
    if (decision != IMAGE_CORRECT) return false;
    PiLink_Cancel();
    test.count = test.index = 0;
    if (align->rotate != last_rotate) {
        motor(ARM_REACH,test.cfg.folded_reach);
        motor(ARM_ROTATE,test.setup.ring.rotate+align->rotate);
    }
    motor(ARM_REACH,test.setup.ring.reach+align->reach);
    add(a);
    test.waiting = WAIT_NONE;
    return false;
}

void ProcessTest_Poll(uint32_t now)
{
    MotorOutcome out;
    if (!test.active) return;
    if (now-test.kept>=1000U) { end("fault","lease"); return; }
    if (test.pi_open) PiLink_Poll(now);
    if (!test.working) return;
    if (test.waiting == WAIT_WHEELS) {
        if (!MotorBus_Result(&out)) return;
        if (!out.ok) { end("fault","wheel_not_stopped"); return; }
        test.waiting = WAIT_NONE;
    }
    if (test.waiting != WAIT_NONE) {
        const Action *a = &test.actions[test.index];
        if (test.waiting == WAIT_ARM) {
            if (!MotorBus_Result(&out)) return;
            test.waiting = WAIT_NONE;
            if (recover_position(&out,a,now)) return;
            const char *error = check_arm(&out,a);
            if (await_arm_read(&out,a,error,now)) return;
            if (error) { end("fault",error); return; }
            test.verified_axes |= 1U<<a->channel;
            if (test.more_travel) {
                (void)issue_arm(a,now);
                return;
            }
            if (test.recovery_used) {
                ++test.recovered_moves[a->channel];
                test.recovery_used = false;
            }
        } else if (test.waiting == WAIT_PWM) {
            if (now-test.started < (uint32_t)test.cfg.servo[a->channel].wait_ms) return;
        } else if (!poll_vision(now)) return;
        test.waiting = WAIT_NONE;
        ++test.index;
        ProcessTest_Report();
    }
    if (test.index == test.count) {
        test.working = false;
        test.phase = "-";
        if (test.step == STAGE_VERIFY) { end("done",NULL); return; }
        test.next = test.step+1;
        test.state = "ready";
        ProcessTest_Report();
        return;
    }
    const Action *a = &test.actions[test.index];
    if (a->type == READ_AXIS || a->type == MOVE_AXIS) {
        (void)issue_arm(a,now);
    } else if (a->type == SET_SERVO) {
        const ServoLimit *s = &test.cfg.servo[a->channel];
        if (!Servo_Hold((PwmPort)(s->port-1),(uint16_t)a->value)) { end("fault","servo"); return; }
        test.started = now;
        test.waiting = WAIT_PWM;
        test.phase = a->channel == TRAY ? "tray" : a->value == test.cfg.closed_us ? "grip" : "open";
        ProcessTest_Report();
    } else begin_vision(a,now);
}
