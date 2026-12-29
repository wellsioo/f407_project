#include "debug_race.h"
#include "axis_pack.h"
#include "attitude.h"
#include "arm_fold.h"
#include "process_test.h"
#include "pi_diag.h"
#include "fp_app.h"
#include "race_app.h"
#include "debug_motion.h"
#include "fixed_start.h"
#include "profile_store.h"
#include "board.h"
#include "fault_log.h"
#include "console.h"
#include "servo_pwm.h"
#include "scoreboard.h"
#include "motor_bus.h"
#include "robot_config.h"
#include <string.h>

/* 只在 debug 任务中修改。上位机先写草稿，整表校验后一次生效。 */
static RaceConfig current, draft;
static bool editing, applied, teaching, screen_test;

/* 端口以本车 race_fields.def 为准，0 沿用固定机构的禁用语义。
 * 在应用时单独校验，旧存档仍可读回，也不会丢弃其他轴的软限位。 */
static bool wiring_mismatch(const RaceConfig *c)
{
    static const char *const ports[] = {"servo[0].port", "servo[1].port", "servo[2].port"};
    unsigned role;
    if (c->screen_port == 5) return true;
    for (role = 0; role < SERVO_ROLES; ++role) {
        const RaceField *field = RaceConfig_Find(ports[role]);
        int32_t port = c->servo[role].port;
        if (!field || (port && port != field->initial)) return true;
    }
    return false;
}

void DebugRace_Init(void)
{
    bool loaded;
    PiDiag_Reset();
    FixedStart_Init();
    ArmFold_Init();
    RaceConfig_Default(&current);
    editing = screen_test = false;
    loaded = Profile_Load(&current) && !wiring_mismatch(&current);
    teaching = loaded && Profile_Saved()->mode == BOOT_TEACH_MARKS;
    applied = loaded && !teaching;
    Axes_Configure(&current);
    if (loaded) DebugMotion_Apply(&current);
    if (loaded && current.road_mode) (void)Attitude_Open((uint32_t)current.imu_baud);
}

static void header(const char *state);

void DebugRace_Boot(uint32_t now)
{
    const SavedProfile *saved = Profile_Saved();
    if (wiring_mismatch(&current)) {
        header("info");
        Console_Print("ERR PARAM reason=wiring\r\n");
        return;
    }
    if (!applied && !teaching && !saved->recovered) return;
    header("info");
    if ((!applied && !teaching) || saved->recovered || !saved->mode) return;
    if (!Board_PowerOn()) {
        Console_Print("DATUM state=skipped reason=reset\r\n");
        return;
    }
    if (!FixedStart_Begin(&current, true, !current.road_mode && saved->mode == BOOT_MATCH,
                          RaceConfig_HasDatum(&current) ? START_VERIFY : START_DATUM, now))
        Console_Print("ERR DATUM reason=busy\r\n");
}

/* 旧台架允许先找零。下发过参数后，手动和自动都必须使用同一套限位。 */
void DebugRace_BoundArm(ArmRequest *request)
{
    const AxisLimit *axis;
    if (!Arm_IsMotion(request) || request->id < 5U || request->id > 7U) return;
    if (!applied && !teaching && !Profile_Saved()->generation) return;
    axis = &current.axis[request->id - 5U];
    request->manual = &current;
    request->expected_ppr = (uint32_t)axis->ppr;
    request->lower = axis->min;
    request->upper = axis->max;
    request->guard_ms = (uint16_t)current.guard_ms;
}

static bool signed_number(const char *s, int32_t *result)
{
    bool negative = *s == '-';
    uint32_t value;
    if (negative || *s == '+') ++s;
    if (!Console_Number(s, INT32_MAX, &value)) return false;
    *result = negative ? -(int32_t)value : (int32_t)value;
    return true;
}

static bool hash_matches(const RaceConfig *cfg, const char *value)
{
    uint32_t hash;
    return Console_Number(value, UINT32_MAX, &hash) && hash == RaceConfig_Hash(cfg);
}

static void header(const char *state)
{
    const SavedProfile *s = Profile_Saved();
    Console_Print("PARAM state=%s count=%u hash=%lu applied=%u saved=%lu gen=%lu "
                  "mask=%u boot=%u recovered=%u datum=%u teach=%u lastdatum=%s lastaxis=%u\r\n",
                  state, race_field_count, (unsigned long)RaceConfig_Hash(&current),
                  (unsigned)applied, (unsigned long)s->hash, (unsigned long)s->generation,
                  s->measured, (unsigned)s->mode, (unsigned)s->recovered, (unsigned)FixedStart_Busy(),
                  (unsigned)teaching, FixedStart_Last(), FixedStart_Axis());
}

static void field_value(const RaceConfig *c, const RaceField *field, const char *state)
{
    Console_Print("PARAM state=%s key=%s value=%ld\r\n",
                  state, field->key, (long)RaceConfig_Get(c, field));
}

static bool apply_draft(const char *hash, bool bench)
{
    const char *error = bench ? RaceConfig_CheckBench(&draft) : RaceConfig_Check(&draft);
    if (wiring_mismatch(&draft)) error = "wiring";
    if (error) Console_Print("ERR PARAM reason=%s\r\n", error);
    else if (!hash_matches(&draft, hash)) Console_Print("ERR PARAM reason=hash\r\n");
    else {
        if ((memcmp(current.drive_x+4,draft.drive_x+4,3*sizeof(int32_t)) ||
             memcmp(current.datum_md,draft.datum_md,sizeof(current.datum_md))) &&
            !MotorBus_References(NULL)) { Console_Print("ERR PARAM reason=busy\r\n"); return true; }
        if (draft.road_mode && (!current.road_mode || current.imu_baud!=draft.imu_baud ||
            Serial_Stats(PORT_IMU).baud!=(uint32_t)draft.imu_baud))
            (void)Attitude_Open((uint32_t)draft.imu_baud);
        current = draft;
        Axes_Configure(&current);
        DebugMotion_Apply(&current);
        teaching = bench;
        applied = !bench;
        editing = false;
        header(bench ? "bench" : "applied");
    }
    return true;
}

/* 仅对已下发参数中的一个插座发 1 秒测试脉冲。不会永久开放旧 pwm 命令。 */
static bool pulse_or_hold(const char *port_text, const char *width_text, bool hold, uint32_t now)
{
    uint32_t port, width;
    unsigned i;
    if ((!applied && !teaching) || editing || !Console_Number(port_text, PWM_COUNT, &port) || !port ||
        !Console_Number(width_text, SERVO_MAX_US, &width)) return false;
    if (Servo_TimedBusy()) return false;
    for (i = 0; i < (current.road_mode ? 2U : SERVO_ROLES); ++i) {
        const ServoLimit *s = &current.servo[i];
        if (s->port == (int32_t)port) {
            PwmPort socket = (PwmPort)(port-1);
            bool ok;
            Servo_Configure(socket, (uint16_t)s->low, (uint16_t)s->high);
            ok = hold ? Servo_Hold(socket, (uint16_t)width) :
                        Servo_Pulse(socket, (uint16_t)width, now);
            Servo_LockAll();
            if (ok) Console_Print("PARAM state=%s port=%u us=%u\r\n",
                                  hold ? "hold" : "pulse", (unsigned)port, (unsigned)width);
            return ok;
        }
    }
    return false;
}

static bool config_command(unsigned n, char **v, uint32_t now)
{
    const RaceField *field;
    int32_t value;
    if (n == 2 && !strcmp(v[1], "info")) {
        header("info");
        return true;
    }
    if (n == 3 && !strcmp(v[1], "get") && (field = RaceConfig_Find(v[2])) != NULL) {
        field_value(&current, field, "read");
        return true;
    }
    if (RaceApp_Locked() || !MotorBus_Idle() || Servo_TimedBusy() || screen_test) return false;
    if (n == 4 && !strcmp(v[1], "hold")) return pulse_or_hold(v[2], v[3], true, now);
    if (n==3 && !strcmp(v[1],"origin") && current.road_mode && !editing &&
        hash_matches(&current,v[2]) && FixedStart_Restore(&current)) {
        Console_Print("DATUM state=origin\r\n");
        return true;
    }
    if (Servo_Busy() && !current.road_mode) return false;
    if (n == 5 && !strcmp(v[1], "save")) {
        uint32_t mask, mode;
        const char *error;
        if (editing || !hash_matches(&current, v[2]) ||
            !Console_Number(v[3], 16383, &mask) ||
            !Console_Number(v[4], BOOT_TEACH_MARKS, &mode) ||
            !(mode == BOOT_TEACH_MARKS ? teaching : applied)) return false;
        error = Profile_Save(&current, (unsigned)mask, (BootMode)mode);
        if (error) Console_Print("ERR PARAM reason=%s\r\n", error);
        else header("saved");
        return true;
    }
    if (n == 3 && current.road_mode && !strcmp(v[1], "confirm"))
        return (applied || teaching) && !editing && hash_matches(&current,v[2]) &&
               FixedStart_Begin(&current, false, false, START_CONFIRM, now);
    if (n == 3 && (!strcmp(v[1], "verify") || !strcmp(v[1], "datum"))) {
        bool verify=v[1][0]=='v';
        if (!verify && RaceConfig_HasDatum(&current) && !Profile_MatchesDatum(&current)) {
            Console_Print("ERR DATUM reason=not_saved\r\n");
            return true;
        }
        return (applied || teaching) && !editing && hash_matches(&current,v[2]) &&
               FixedStart_Begin(&current, Board_PowerOn() && (verify || RaceConfig_HasDatum(&current)),
                                false, verify ? START_VERIFY : START_DATUM, now);
    }
    if (n == 2 && !strcmp(v[1], "begin")) {
        draft = current;
        editing = true;
        header("begin");
        return true;
    }
    if (n == 2 && !strcmp(v[1], "discard")) {
        editing = false;
        header("discard");
        return true;
    }
    if (n == 4 && !strcmp(v[1], "pulse")) return pulse_or_hold(v[2], v[3], false, now);
    if (!editing) return false;
    if (n == 4 && !strcmp(v[1], "set")) {
        field = RaceConfig_Find(v[2]);
        if (!signed_number(v[3], &value) || !RaceConfig_Set(&draft, field, value))
            return false;
        field_value(&draft, field, "set");
        return true;
    }
    if (n == 3 && !strcmp(v[1], "apply")) return apply_draft(v[2], false);
    if (n == 3 && !strcmp(v[1], "bench")) return apply_draft(v[2], true);
    return false;
}

/* 新版分段和整圈共用尾部参数。旧指令不带控制方式，保持原定距语义。 */
static bool test_control(SegmentTest *test, const char *kind, const char *turn)
{
    uint32_t rpm;
    if (strcmp(kind,"pose") && strcmp(kind,"line")) return false;
    if (!Console_Number(turn,BENCH_TURN_MAX_RPM,&rpm) || rpm < 5U) return false;
    test->pose_control = !strcmp(kind,"pose");
    test->turn_rpm = (uint16_t)rpm;
    return true;
}

static bool race_command(unsigned n, char **v)
{
    uint32_t number;
    if (n == 2 && !strcmp(v[1], "status")) {
        RaceApp_Report(true);
        return true;
    }
    if (n == 2 && !strcmp(v[1], "stop")) {
        if (!RaceApp_Abort()) MotorBus_Stop();
        return true;
    }
    if (n == 3 && !strcmp(v[1],"stow")) {
        return !editing && Console_Number(v[2],UINT32_MAX,&number) && RaceApp_Stow(number);
    }
    if (n == 4 && !strcmp(v[1], "go")) {
        if (editing || !hash_matches(&current,v[2]) || !Console_Number(v[3],UINT32_MAX,&number) ||
            !RaceApp_Go(number)) Console_Print("ERR RACE reason=host_not_ready\r\n");
        return true;
    }
    if (n == 3 && !strcmp(v[1], "beat") && Console_Number(v[2],UINT32_MAX,&number)) {
        (void)RaceApp_Beat(number);
        return true;
    }
    if (editing || RaceApp_Locked()) return false;
    if ((n == 9U || n == 11U) && !strcmp(v[1],"segment")) {
        SegmentTest test = {.from=SITE_NONE};
        uint32_t from, to, rpm, mode, mount, advance;
        if ((!applied && !teaching) || !hash_matches(&current,v[2]) ||
            !Console_Number(v[3],SITE_STORE,&from) || !Console_Number(v[4],SITE_STORE,&to) ||
            !Console_Number(v[5],BENCH_MANUAL_MAX_RPM,&rpm) || !Console_Number(v[6],LOC_KALMAN,&mode) ||
            !Console_Number(v[7],4,&mount) || !Console_Number(v[8],1,&advance)) return false;
        test.from = (TestSite)from;
        test.to = (TestSite)to;
        test.rpm = (uint16_t)rpm;
        test.source.mode = (PositionMode)mode;
        test.source.mount = (uint8_t)mount;
        test.advance = advance != 0U;
        if (n == 11U && !test_control(&test,v[9],v[10])) return false;
        return RaceApp_Segment(&current,&test);
    }
    if (n == 9U && (!strcmp(v[1],"chassis") || !strcmp(v[1],"survey")) && !strcmp(v[3],"pc")) {
        SegmentTest test = {.from=SITE_NONE};
        uint32_t rpm, mode, mount;
        if ((!applied && !teaching) || !hash_matches(&current,v[2]) ||
            !Console_Number(v[4],BENCH_MANUAL_MAX_RPM,&rpm) ||
            !Console_Number(v[5],LOC_KALMAN,&mode) || !Console_Number(v[6],4,&mount) ||
            !test_control(&test,v[7],v[8])) return false;
        test.rpm = (uint16_t)rpm;
        test.source.mode = (PositionMode)mode;
        test.source.mount = (uint8_t)mount;
        test.survey = !strcmp(v[1],"survey");
        return RaceApp_Circuit(&current,&test);
    }
    /* 保留较早的上位机空场准备格式。 */
    if ((n == 4 || n == 5) && !strcmp(v[1], "chassis") && !strcmp(v[3], "pc")) {
        const char *error;
        uint32_t mount = 0;
        if ((!applied && !teaching) || !hash_matches(&current, v[2])) return false;
        if (n == 5 && !Console_Number(v[4],4,&mount)) return false;
        error = RaceConfig_CheckRoute(&current);
        if (error) {
            Console_Print("ERR RACE reason=%s\r\n", error);
            return true;
        }
        return RaceApp_RequestMounted(&current, RUN_CHASSIS, mount);
    }
    if (teaching) return false;
    if (n == 4 && !strcmp(v[1], "dry") && Console_Number(v[3], 3, &number))
        return RaceApp_Request(&current, RUN_DRY, number, v[2]);
    /* 本次下发或从已校验的 Flash 记录恢复后才生效。 */
    if (!applied || n < 3 || !hash_matches(&current, v[n-1])) return false;
    if (n == 3 && !strcmp(v[1], "ready"))
        return RaceApp_Request(&current, RUN_AUTO, 0, NULL);
    if (n == 4 && !strcmp(v[1], "ready") && Console_Number(v[2],4,&number))
        return RaceApp_RequestMounted(&current, RUN_AUTO, number);
    if (n == 5 && !strcmp(v[1], "trial") && Console_Number(v[2], 24, &number))
        return RaceApp_Request(&current, RUN_TRIAL, number, v[3]);
    if (n == 5 && !strcmp(v[1], "blind") && Console_Number(v[2], 24, &number))
        return RaceApp_Request(&current, RUN_BLIND, number, v[3]);
    return false;
}

/* 屏幕联调只允许合法的四段码和 0..12 计数，不能透传任意屏指令。 */
static bool test_screen(unsigned argc, char **argv, uint32_t now)
{
    uint32_t picked = 0, placed = 0;
    const char *code = NULL;
    if (editing || screen_test || RaceApp_Locked() || !current.screen_port ||
        !MotorBus_Idle() || Servo_Busy()) return false;
    if (argc == 5 && !strcmp(argv[1], "test")) {
        code = argv[2];
        if (!Console_Number(argv[3], 12, &picked) || !Console_Number(argv[4], 12, &placed))
            return false;
    } else if (argc != 2 || strcmp(argv[1], "clear")) return false;
    screen_test = Screen_Start(&current, code, picked, placed, true, now);
    if (screen_test) Console_Print("SCREEN state=writing port=%ld baud=%ld\r\n",
                                   (long)current.screen_port, (long)current.screen_baud);
    return screen_test;
}

void DebugRace_Poll(uint32_t now)
{
    ScreenState state;
    FpApp_Report(false);
    PiDiag_Poll(now);
    FixedStart_Poll(now);
    ArmFold_Poll(now);
    ProcessTest_Poll(now);
    if (!screen_test) return;
    state = Screen_Poll(now);
    if (state == SCREEN_WAIT) return;
    if (state == SCREEN_VERIFIED) {
        if (Screen_StockLayout()) Console_Print("SCREEN state=verified fields=3 layout=testplay\r\n");
        else Console_Print("SCREEN state=verified fields=6\r\n");
    }
    else Console_Print("ERR SCREEN reason=%s\r\n", Screen_Error());
    screen_test = false;
}

static bool observe_target(unsigned argc, char **argv)
{
    uint32_t item;
    RunMode mode;
    if (argc != 5 || (!applied && !teaching) || editing || screen_test ||
        !Console_Number(argv[1], 24, &item) || !item || !hash_matches(&current, argv[4]))
        return false;
    if (!strcmp(argv[2], "src")) mode = RUN_LOOK_SOURCE;
    else if (!strcmp(argv[2], "dst")) mode = RUN_LOOK_DESTINATION;
    else if (!strcmp(argv[2], "verify")) mode = RUN_LOOK_DROP;
    else return false;
    return RaceApp_Request(&current, mode, item, argv[3]);
}

/* FP 是独立的比赛入口。监听没有执行许可，准备必须显式指定实测场地位姿。 */
static const char *fp_command(unsigned n, char **v)
{
    const SavedProfile *saved = Profile_Saved();
    uint32_t x, y, yaw, rpm;
    bool drive_check = n >= 2 && !strcmp(v[1], "drivecheck");
    if (n == 2 && !strcmp(v[1], "status")) { FpApp_Report(true); return NULL; }
    if (n == 2 && !strcmp(v[1], "stop")) {
        if (!FpApp_Abort()) FpApp_Report(true);
        return NULL;
    }
    if (n == 4 && (!strcmp(v[1],"go") || !strcmp(v[1],"beat"))) {
        uint32_t ticket;
        if (!hash_matches(&current,v[2]) || !Console_Number(v[3],UINT32_MAX,&ticket))
            return "config";
        if (!strcmp(v[1],"beat")) { (void)FpApp_Beat(ticket); return NULL; }
        return FpApp_Go(ticket) ? NULL : "host_not_ready";
    }
    if (n == 2 && !strcmp(v[1], "finish")) return FpApp_Finish() ? NULL : "not_finished";
    if (FixedStart_Busy() || PiDiag_Busy() || editing || screen_test ||
        RaceApp_Locked() || !MotorBus_Idle() ||
        (drive_check ? Servo_TimedBusy() : Servo_Busy())) return "busy";
    if (n == 2 && !strcmp(v[1], "listen"))
        return FpApp_Start(&current, 0, 0, 0, true) ? NULL : "busy";
    if (n != (drive_check ? 7U : 6U) || (!drive_check && strcmp(v[1], "ready")) || !Console_Number(v[2],2148,&x) || x < 252 ||
        !Console_Number(v[3],2148,&y) || y < 252 || !Console_Number(v[4],35999,&yaw)) return "args";
    if (drive_check) {
        if (!Console_Number(v[6], CHASSIS_MAX_RPM, &rpm) || rpm < FP_DRIVE_CHECK_MIN_RPM)
            return "fp_test_rpm";
        if (!applied || teaching || !hash_matches(&current,v[5]) || current.pi_baud != 115200)
            return "config";
        return FpApp_StartDriveCheck(&current,(uint16_t)x,(uint16_t)y,(uint16_t)yaw,(uint16_t)rpm) ? NULL : "busy";
    }
    if (!applied || teaching || current.chassis_only || !hash_matches(&current,v[5]) ||
        current.pi_baud != 115200 || current.screen_port != 4 || RaceConfig_Check(&current))
        return "config";
    if (!saved->generation || saved->recovered || saved->hash != RaceConfig_Hash(&current) ||
        (saved->measured & 8191U) != 8191U) return "unmeasured";
    return FpApp_Start(&current,(uint16_t)x,(uint16_t)y,(uint16_t)yaw,false) ? NULL : "busy";
}

static const char *fold_command(unsigned argc, char **argv, uint32_t now)
{
    uint32_t rpm;
    if (ArmFold_Busy() || FixedStart_Busy() || PiDiag_Busy() ||
        screen_test || RaceApp_Locked() || !MotorBus_Idle() || Servo_TimedBusy()) return "busy";
    if (argc != 3 || !Console_Number(argv[2], current.road_mode ? 300U : ARM_MAX_RPM, &rpm) || rpm < ARM_MIN_RPM)
        return "args";
    if ((!applied && !teaching) || editing || !hash_matches(&current, argv[1])) return "profile";
    if (current.road_mode)
        for (unsigned i=0; i<ARM_AXES; ++i)
            if (rpm > (unsigned)current.axis[i].rpm) return "speed";
    ArmFold_Begin(&current, (uint16_t)rpm, false, now);
    return NULL;
}

static const char *process_command(unsigned n, char **v, uint32_t now)
{
    uint32_t id, step, slot, station, color, rpm;
    ProcessTestSetup setup;
    if (n==2 && !strcmp(v[1],"status")) { ProcessTest_Report(); return NULL; }
    if (n==2 && !strcmp(v[1],"stop")) { ProcessTest_Stop(); return NULL; }
    if (n==3 && !strcmp(v[1],"beat") && Console_Number(v[2],UINT32_MAX,&id)) {
        (void)ProcessTest_Keep(id,now);
        return NULL;
    }
    if (n==4 && !strcmp(v[1],"step") && Console_Number(v[2],UINT32_MAX,&id) &&
        Console_Number(v[3],6,&step))
        return ProcessTest_Step(id,step,now) ? NULL : "sequence";
    if (n!=13 && n!=15) return "args";
    if (!strcmp(v[1],"begin")) setup.kind=TEST_PROCESS;
    else if (!strcmp(v[1],"pc2")) setup.kind=TEST_PC2;
    else if (!strcmp(v[1],"fixed")) setup.kind=TEST_FIXED;
    else if (!strcmp(v[1],"pick")) setup.kind=TEST_RAW;
    else if (!strcmp(v[1],"back")) setup.kind=TEST_RETURN;
    else if (!strcmp(v[1],"store")) setup.kind=TEST_STORE;
    else if (!strcmp(v[1],"stack")) setup.kind=TEST_STACK;
    else return "args";
    unsigned pose = n-6;
    for (unsigned i=0;i<ARM_AXES;++i) {
        if (!Console_Number(v[n==13 ? 6 : 6+i],ARM_PROCESS_MAX_RPM,&rpm)) return "args";
        setup.rpm[i] = (uint16_t)rpm;
    }
    if (
        !Console_Number(v[3],3,&slot) || !Console_Number(v[4],3,&station) ||
        !Console_Number(v[5],6,&color) ||
        !signed_number(v[pose],&setup.tray.rotate) || !signed_number(v[pose+1],&setup.tray.lift) ||
        !signed_number(v[pose+2],&setup.tray.reach) || !signed_number(v[pose+3],&setup.ring.rotate) ||
        !signed_number(v[pose+4],&setup.ring.lift) || !signed_number(v[pose+5],&setup.ring.reach))
        return "args";
    if (FixedStart_Busy() || PiDiag_Busy() || FpApp_Busy() ||
        ArmFold_Busy() || RaceApp_Locked() || editing || screen_test)
        return "busy";
    if ((!applied && !teaching) || !hash_matches(&current,v[2])) return "profile";
    if (wiring_mismatch(&current)) return "wiring";
    setup.slot = (uint8_t)slot;
    setup.station = (uint8_t)station;
    setup.color = (uint8_t)color;
    return ProcessTest_Begin(&current,&setup,now);
}

bool DebugRace_Command(unsigned argc, char **argv, uint32_t now)
{
    if (current.road_mode && (!strcmp(argv[0],"race") || !strcmp(argv[0],"fp") ||
        !strcmp(argv[0],"drop") || !strcmp(argv[0],"pidiag"))) {
        if (argc==2 && !strcmp(argv[1],"stop")) MotorBus_Stop();
        else Console_Print("ERR legacy mode disabled\r\n");
        return true;
    }
    if (!strcmp(argv[0],"drop")) {
        const char *error = process_command(argc,argv,now);
        if (error) Console_Print("DROP state=refused reason=%s\r\n",error);
        return true;
    }
    if (ProcessTest_Active()) {
        if ((argc==1 && !strcmp(argv[0],"stop")) ||
            (argc==2 && !strcmp(argv[0],"race") && !strcmp(argv[1],"stop")))
            ProcessTest_Stop();
        else Console_Print("ERR DROP reason=busy\r\n");
        return true;
    }
    if (!strcmp(argv[0], "fold")) {
        const char *problem = fold_command(argc, argv, now);
        if (problem) Console_Print("FOLD state=refused id=0 reason=%s\r\n", problem);
        return true;
    }
    if (ArmFold_Busy()) {
        if (argc == 1 && !strcmp(argv[0], "keep")) ArmFold_Keep(now);
        else if ((argc == 1 && !strcmp(argv[0], "stop")) ||
                 (argc == 2 && !strcmp(argv[0], "race") && !strcmp(argv[1], "stop")))
            ArmFold_Cancel();
        else Console_Print("ERR FOLD reason=busy\r\n");
        return true;
    }
    if (!strcmp(argv[0], "fp")) {
        const char *problem = fp_command(argc, argv);
        if (problem) Console_Print("ERR FP reason=%s\r\n", problem);
        return true;
    }
    if (FpApp_Busy()) {
        if (argc == 1 && (!strcmp(argv[0],"nav") || !strcmp(argv[0],"imu"))) return false;
        if ((argc == 1 && !strcmp(argv[0],"stop")) ||
            (argc == 2 && !strcmp(argv[0],"race") && !strcmp(argv[1],"stop"))) FpApp_Abort();
        else Console_Print("ERR FP reason=busy\r\n");
        return true;
    }
    /* debug 任务是唯一受理台架请求的入口。自检期间独占 UART5，保留停机。 */
    if (!strcmp(argv[0], "pidiag")) {
        bool idle = !FixedStart_Busy() && !editing &&
                    !screen_test && !RaceApp_Locked() && MotorBus_Idle() && !Servo_Busy();
        PiDiag_Command(argc, argv, &current, idle, now);
        return true;
    }
    if (PiDiag_Busy()) {
        if (argc == 1 && !strcmp(argv[0], "stop")) {
            PiDiag_Cancel();
            return false; /* 继续让原有 stop 处理电机 */
        }
        if (argc == 2 && !strcmp(argv[0], "race") && !strcmp(argv[1], "stop")) PiDiag_Cancel();
        else if (argc == 2 && !strcmp(argv[0], "pwm") && !strcmp(argv[1], "off")) return false;
        else Console_Print("ERR PITEST reason=busy\r\n");
        return true;
    }
    if (FixedStart_Busy() && !(argc >= 2 && !strcmp(argv[0], "cfg") &&
            (!strcmp(argv[1], "info") || !strcmp(argv[1], "get")))) {
        if ((argc == 1 && !strcmp(argv[0], "stop")) ||
            (argc == 2 && !strcmp(argv[0], "race") && !strcmp(argv[1], "stop")))
            FixedStart_Cancel();
        else Console_Print("ERR DATUM reason=busy\r\n");
        return true;
    }
    if (screen_test && !strcmp(argv[0], "qr")) {
        Console_Print("ERR SCREEN reason=busy\r\n");
    } else if (!strcmp(argv[0], "sight")) {
        if (!observe_target(argc, argv)) Console_Print("ERR RACE reason=check_config_or_busy\r\n");
    } else if (!strcmp(argv[0], "screen")) {
        if (!test_screen(argc, argv, now)) Console_Print("ERR SCREEN reason=port_or_args_or_busy\r\n");
    } else if (!strcmp(argv[0], "cfg")) {
        if (!config_command(argc, argv, now))
            Console_Print("ERR PARAM reason=busy_or_value\r\n");
    } else if (!strcmp(argv[0], "fault")) {
        if (argc == 1) {
            char line[FAULT_LINE_SIZE];
            FaultLog_Format(line, sizeof(line));
            Console_Print("%s\r\n", line);
        } else if (argc == 2 && !strcmp(argv[1], "clear") &&
                   !RaceApp_Locked() && MotorBus_Idle()) {
            FaultLog_Clear();
            RaceApp_ClearFaultLatch();
            Console_Print("FAULT state=cleared\r\n");
        } else {
            Console_Print("ERR FAULT reason=busy_or_args\r\n");
        }
    } else if (!strcmp(argv[0], "race")) {
        if (!race_command(argc, argv)) Console_Print("ERR RACE reason=check_config_or_busy\r\n");
    } else if (argc == 1 && !strcmp(argv[0], "stop") && RaceApp_Abort()) {
        Console_Print("RACE stopping\r\n");
    } else return false;
    return true;
}
