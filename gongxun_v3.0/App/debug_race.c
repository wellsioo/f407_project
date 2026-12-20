#include "debug_race.h"
#include "race_app.h"
#include "debug_motion.h"
#include "race_io.h"
#include "fault_log.h"
#include "console.h"
#include "servo_pwm.h"
#include "scoreboard.h"
#include "motor_bus.h"
#include <string.h>

/* 只在 debug 任务中修改。上位机先写草稿，整表校验后一次生效。 */
static RaceConfig current, draft;
static bool editing, applied, screen_test;

void DebugRace_Init(void)
{
    RaceConfig_Default(&current);
    editing = applied = screen_test = false;
}

/* 旧台架允许先找零。下发过参数后，手动和自动都必须使用同一套限位。 */
void DebugRace_BoundArm(ArmRequest *request)
{
    const AxisLimit *axis;
    if (!applied || !Arm_IsMotion(request) || request->id < 5U || request->id > 7U) return;
    axis = &current.axis[request->id - 5U];
    request->expected_ppr = (uint32_t)axis->ppr;
    request->lower = axis->min;
    request->upper = axis->max;
    request->guard_ms = (uint16_t)current.guard_ms;
    request->accel = (uint8_t)current.arm_accel;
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
    Console_Print("PARAM state=%s count=%u hash=%lu applied=%u\r\n",
                  state, race_field_count, (unsigned long)RaceConfig_Hash(&current),
                  (unsigned)applied);
}

static void field_value(const RaceConfig *c, const RaceField *field, const char *state)
{
    Console_Print("PARAM state=%s key=%s value=%ld\r\n",
                  state, field->key, (long)RaceConfig_Get(c, field));
}

static bool apply_draft(const char *hash)
{
    const char *error = RaceConfig_Check(&draft);
    if (error) Console_Print("ERR PARAM reason=%s\r\n", error);
    else if (!hash_matches(&draft, hash)) Console_Print("ERR PARAM reason=hash\r\n");
    else {
        TravelCalibration travel;
        current = draft;
        RaceIo_Travel(&current, &travel);
        DebugMotion_SetTravel(&travel);
        applied = true;
        editing = false;
        header("applied");
    }
    return true;
}

/* 仅对已下发参数中的一个插座发 1 秒测试脉冲。不会永久开放旧 pwm 命令。 */
static bool pulse_or_hold(const char *port_text, const char *width_text, bool hold, uint32_t now)
{
    uint32_t port, width;
    unsigned i;
    if (!applied || editing || !Console_Number(port_text, PWM_COUNT, &port) || !port ||
        !Console_Number(width_text, 2500, &width)) return false;
    if (Servo_TimedBusy()) return false;
    for (i = 0; i < SERVO_ROLES; ++i) {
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
    if (Servo_Busy()) return false;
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
    if (n == 3 && !strcmp(v[1], "apply")) return apply_draft(v[2]);
    return false;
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
    if (editing || RaceApp_Locked()) return false;
    if (n == 4 && !strcmp(v[1], "dry") && Console_Number(v[3], 3, &number))
        return RaceApp_Request(&current, RUN_DRY, number, v[2]);
    /* 每次复位后都须重新应用。校验值标识本次实测档案，不作身份认证。 */
    if (!applied || n < 3 || !hash_matches(&current, v[n-1])) return false;
    if (n == 3 && !strcmp(v[1], "ready"))
        return RaceApp_Request(&current, RUN_AUTO, 0, NULL);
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
    if (!screen_test) return;
    state = Screen_Poll(now);
    if (state == SCREEN_WAIT) return;
    if (state == SCREEN_VERIFIED) Console_Print("SCREEN state=verified fields=6\r\n");
    else Console_Print("ERR SCREEN reason=%s\r\n", Screen_Error());
    screen_test = false;
}

static bool observe_target(unsigned argc, char **argv)
{
    uint32_t item;
    RunMode mode;
    if (argc != 5 || !applied || editing || screen_test ||
        !Console_Number(argv[1], 24, &item) || !item || !hash_matches(&current, argv[4]))
        return false;
    if (!strcmp(argv[2], "src")) mode = RUN_LOOK_SOURCE;
    else if (!strcmp(argv[2], "dst")) mode = RUN_LOOK_DESTINATION;
    else if (!strcmp(argv[2], "verify")) mode = RUN_LOOK_DROP;
    else return false;
    return RaceApp_Request(&current, mode, item, argv[3]);
}

bool DebugRace_Command(unsigned argc, char **argv, uint32_t now)
{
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
