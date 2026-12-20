#include "race_app.h"
#include "fp_app.h"
#include "race_io.h"
#include "race_status.h"
#include "fault_log.h"
#include "rehearsal.h"
#include "motor_bus.h"
#include "pi_link.h"
#include "scoreboard.h"
#include "servo_pwm.h"
#include "attitude.h"
#include "board.h"
#include "console.h"
#include "runtime.h"
#include <string.h>
#include <stdio.h>

static struct {
    RaceConfig cfg;
    RunMode mode;
    unsigned number;
    char code[16];
    bool reserved, pending, abort, from_power;
} request;

static Race race;
static RaceIo io;
static Rehearsal sim;
static bool armed, released, previous_key, fault_latched;
static volatile unsigned standby;
static uint32_t screen_retry;
unsigned RaceApp_Standby(void) { return standby; }
static bool key_down, press_ready;
static uint32_t pressed_at;
static uint32_t edge_ms, reported_at, sim_at;
static char status[RACE_LINE_SIZE] = "RACE mode=- state=idle stage=- error=-";
static bool changed;
static Sight latest;
static unsigned required_frames;
static uint32_t last_report;

bool RaceApp_FaultLatched(void) { return fault_latched; }
void RaceApp_ClearFaultLatch(void) { fault_latched = false; }

/* 只有三种状态具备执行器权限。观察和空跑结束也不碰电机与 PWM。 */
static bool moves_hardware(RunMode mode)
{
    return mode == RUN_AUTO || mode == RUN_TRIAL || mode == RUN_BLIND;
}

static bool observes(RunMode mode)
{
    return mode == RUN_LOOK_SOURCE || mode == RUN_LOOK_DESTINATION || mode == RUN_LOOK_DROP;
}

static const char *mode_name(void)
{
    if (request.mode == RUN_DRY) return "dry";
    if (observes(request.mode)) return "look";
    if (request.mode == RUN_BLIND) return "blind";
    return request.mode == RUN_TRIAL ? "trial" : "auto";
}

static void record_and_show_fault(const Race *r, const char *err_override, MatchStage stage_override)
{
    const char *err = err_override ? err_override : (r ? r->error : NULL);
    uint8_t id = Fault_Id(err);
    if (!id || !strcmp(err, "canceled")) return;
    fault_latched = true;
    FaultLog_Record(r, err_override, stage_override);
    if (request.cfg.screen_port == 0) PiLink_SendFault(r, id);
    else Screen_ShowFault(&request.cfg, r ? r->match.code : NULL,
                          r ? r->match.actual.picked : 0U,
                          r ? r->match.actual.placed : 0U,
                          id, Match_StageName(err_override ? stage_override : r->segment));
}

static void publish(const char *line, uint32_t now, const Sight *sight)
{
    Runtime_Lock();
    strcpy(status, line);
    if (sight) latest = *sight;
    else latest.ticket = 0;
    changed = true;
    Runtime_Unlock();
    reported_at = now;
}

void RaceApp_Report(bool force)
{
    char line[RACE_LINE_SIZE];
    bool report;
    Sight sight;
    unsigned needed;
    Runtime_Lock();
    report = force || changed;
    if (!report) {
        Runtime_Unlock();
        return;
    }
    strcpy(line, status);
    sight = latest;
    needed = required_frames;
    changed = false;
    Runtime_Unlock();
    Console_Print("%s\r\n", line);
    if (sight.ticket && (force || last_report != sight.ticket)) {
        last_report = sight.ticket;
        RaceStatus_Sight(line, &sight, needed);
        Console_Print("%s\r\n", line);
    }
}

bool RaceApp_Locked(void)
{
    bool locked;
    Runtime_Lock();
    locked = request.reserved;
    Runtime_Unlock();
    return locked || FpApp_Busy();
}

static bool reserve(const RaceConfig *c, RunMode mode, unsigned number, const char *code,
                    bool from_power)
{
    TaskCode plan;
    if (RaceApp_Locked() || !MotorBus_Idle() || Servo_TimedBusy() ||
        Screen_State() == SCREEN_WAIT || RaceConfig_Check(c))
        return false;
    if (mode != RUN_DRY && !moves_hardware(mode) && !observes(mode)) return false;
    if (mode != RUN_AUTO && !TaskCode_Parse(code, &plan)) return false;
    if ((mode == RUN_DRY && number > FROZEN_CAMERA) ||
        ((mode == RUN_TRIAL || mode == RUN_BLIND || observes(mode)) && (!number || number > 24))) return false;
    /* 只在最终发布时关调度，避免大块拷贝影响电机轮询。 */
    request.cfg = *c;
    request.from_power = from_power;
    request.mode = mode;
    request.number = number;
    if (mode != RUN_AUTO) memcpy(request.code, code, sizeof(request.code));
    Runtime_Lock();
    latest.ticket = 0;
    required_frames = (unsigned)c->stable_frames;
    request.abort = false;
    request.reserved = request.pending = true;
    Runtime_Unlock();
    return true;
}

bool RaceApp_Request(const RaceConfig *c, RunMode mode, unsigned number, const char *code)
{
    return reserve(c, mode, number, code, false);
}

bool RaceApp_FromPower(const RaceConfig *cfg)
{
    return reserve(cfg, RUN_AUTO, 0, NULL, true);
}

bool RaceApp_Abort(void)
{
    bool locked, real;
    Runtime_Lock();
    locked = request.reserved;
    real = locked && moves_hardware(request.mode);
    if (locked) request.abort = true;
    Runtime_Unlock();
    if (real) MotorBus_Abort();
    return FpApp_Abort() || locked;
}

static void release_request(void)
{
    standby = 0;
    armed = false;
    if (moves_hardware(request.mode)) Screen_Cancel();
    if (observes(request.mode)) PiLink_Cancel();
    Runtime_Lock();
    request.reserved = false;
    Runtime_Unlock();
}

static void start(uint32_t now)
{
    unsigned trial = (request.mode == RUN_TRIAL || request.mode == RUN_BLIND) ? request.number : 0;
    standby = 0;
    armed = false;
    if (observes(request.mode)) {
        LookAt view = request.mode == RUN_LOOK_SOURCE ? LOOK_SOURCE :
                      request.mode == RUN_LOOK_DESTINATION ? LOOK_DESTINATION : LOOK_DROP;
        Race_BeginObservation(&race, &request.cfg, now, request.number, request.code, view);
        if (!PiLink_Open((uint32_t)request.cfg.pi_baud, now)) Race_Fail(&race, "ports");
        io.ticket = 0;
        reported_at = now - 200U;
        return;
    }
    if (request.mode == RUN_BLIND) Race_BeginBlind(&race, &request.cfg, now, trial, request.code);
    else Race_Begin(&race, &request.cfg, now, trial, request.code);
    if (request.mode == RUN_DRY) {
        Rehearsal_Init(&sim, request.code, request.number);
        sim_at = now - 25U;
    } else RaceIo_StartMode(&io, &request.cfg, request.mode == RUN_BLIND);
    reported_at = now - 200U;
}

/* 单键只在松开时判定启动。按住进入待机、按键抖动及长按切区不会发车。
 * 运行中再次按下立即请求停机，不再等待松手。 */
static void wait_button(uint32_t now, bool pressed)
{
    bool blind = request.mode == RUN_BLIND;
    bool direct = !blind && request.cfg.screen_port != 0;
    ScreenState screen = direct ? Screen_Poll(now) : SCREEN_IDLE;
    bool screen_ok = !direct || screen == SCREEN_VERIFIED ||
                     (request.cfg.tolerant_mode && screen == SCREEN_FAULT);
    bool ready = RaceIo_ReadyMode(blind, now) && screen_ok;
    if (request.from_power) {
        /* 上电时屏、树莓派、驱动启动时间各异。正式发令前不因慢启动消耗一轮。 */
        standby = ready ? (unsigned)request.cfg.zone : 3U;
        if (direct && screen == SCREEN_FAULT && !request.cfg.tolerant_mode &&
            now - screen_retry >= 1600U) {
            screen_retry = now;
            (void)Screen_Start(&request.cfg, NULL, 0, 0, true, now);
        }
    }
    if (direct && screen == SCREEN_FAULT && !request.cfg.tolerant_mode && !request.from_power) {
        char line[160];
        char err_code[5];
        const char *err = Screen_Error();
        Fault_Code(err, err_code);
        record_and_show_fault(NULL, err, CHECK_ROBOT);
        snprintf(line, sizeof(line),
                 "RACE mode=%s state=fault stage=check error=%s err_code=%s tol=0 warn=-",
                 mode_name(), err, err_code);
        publish(line, now, NULL);
        release_request();
        return;
    }
    if (pressed != previous_key) {
        previous_key = pressed;
        edge_ms = now;
        if (pressed && !key_down) press_ready = ready;
    }
    if (!ready) press_ready = false;
    if (now - edge_ms >= 35U) {
        if (pressed && released && !key_down) {
            key_down = true;
            released = false;
            pressed_at = edge_ms;
        } else if (!pressed && key_down) {
            uint32_t held = edge_ms - pressed_at;
            key_down = false;
            released = true;
            if (held >= 1500U && held < 4000U && request.mode == RUN_AUTO) {
                request.cfg.zone = 3 - request.cfg.zone;
                reported_at = now - 300U;
            } else if (held >= 35U && held < 800U && press_ready && ready) {
                start(now);
                return;
            }
        } else if (!pressed) released = true;
    }
    if (key_down && pressed && now-pressed_at >= 4000U) {
        publish("RACE mode=- state=fault stage=check error=canceled", now, NULL);
        release_request();
        return;
    }
    standby = ready ? (unsigned)request.cfg.zone : 3U;
    if (now - reported_at >= 300U) {
        HeadingSample h = Attitude_Heading();
        char line[160];
        snprintf(line, sizeof(line),
                 "RACE mode=%s state=armed stage=check ready=%u pi=%u imu=%u release=%u screen=%s error=- zone=%ld boot=%u",
                 mode_name(), (unsigned)ready, (unsigned)(blind ? 0 : PiLink_Alive(now)),
                 (unsigned)(blind ? 0 : Heading_Fresh(&h, now)), (unsigned)released,
                 blind ? "off" : !direct ? "pi" : screen == SCREEN_VERIFIED ? "ok" :
                 screen == SCREEN_FAULT ? "warn" : "wait", (long)request.cfg.zone,
                 (unsigned)request.from_power);
        publish(line, now, NULL);
    }
}

static void run_dry(uint32_t now)
{
    const RaceOrder *o;
    RaceReply reply;
    if (now - sim_at < 25U) return;
    sim_at = now;
    o = Race_Next(&race, now);
    if (o) {
        Rehearsal_Respond(&sim, o, &reply);
        Race_Reply(&race, &reply, now);
    }
}

/* 只接树莓派即可。这里不调用 RaceIo_Start / RaceIo_Poll，
 * 即使后续新增动作，也不允许从观测入口驱动执行器。 */
static void view_camera(uint32_t now)
{
    const RaceOrder *o;
    RaceReply reply;
    if (!PiLink_Alive(now)) {
        if (now - race.started >= 1200U) Race_Fail(&race, "pi_lost");
        return;
    }
    o = Race_Next(&race, now);
    if (!o) return;
    if (o->action.type != AIM && o->action.type != CHECK_SLOT && o->action.type != VERIFY_DROP) {
        Race_Fail(&race, "dispatch");
        return;
    }
    if (io.ticket != o->ticket) {
        io.ticket = o->ticket;
        if (!PiLink_Request(&race, now)) Race_Fail(&race, "dispatch");
    } else if (PiLink_Reply(&reply)) Race_Reply(&race, &reply, now);
}

void RaceApp_Poll(uint32_t now)
{
    bool pending, cancel, real;
    uint8_t keys;
    char line[RACE_LINE_SIZE];
    Runtime_Lock();
    if (!request.reserved) {
        Runtime_Unlock();
        FpApp_Poll(now);
        return;
    }
    pending = request.pending;
    request.pending = false;
    cancel = request.abort;
    Runtime_Unlock();
    keys = Board_ReadKeys();
    real = moves_hardware(request.mode);
    if (pending) {
        armed = real;
        screen_retry = now;
        standby = request.from_power ? 3U : 0U;
        released = false;
        key_down = press_ready = false;
        previous_key = (keys & 1U) != 0;
        edge_ms = now;
        reported_at = now - 300U;
        if (real && !RaceIo_OpenMode(&request.cfg, request.mode == RUN_BLIND, now)) {
            if (request.from_power || !request.cfg.tolerant_mode || request.mode == RUN_BLIND) {
                record_and_show_fault(NULL, "ports", CHECK_ROBOT);
                publish("RACE mode=- state=fault stage=check error=ports err_code=E39 tol=0 warn=-", now, NULL);
                release_request();
                return;
            }
        }
        if (!real) start(now);
    }
    if (cancel || (!armed && keys)) {
        if (armed) {
            record_and_show_fault(NULL, "canceled", CHECK_ROBOT);
            publish("RACE mode=- state=fault stage=check error=canceled err_code=E49 tol=0 warn=-", now, NULL);
            release_request();
            return;
        }
        Race_Fail(&race, "canceled");
    }
    if ((real && request.mode != RUN_BLIND) || observes(request.mode)) PiLink_Poll(now);
    if (armed) {
        wait_button(now, (keys & 1U) != 0);
        return;
    }
    if (race.state == RACE_RUNNING) {
        if (real) RaceIo_Poll(&io, &race, now);
        else if (observes(request.mode)) view_camera(now);
        else run_dry(now);
    }
    if (race.state != RACE_RUNNING || now - reported_at >= 200U) {
        RaceStatus_Format(line, &race, mode_name());
        publish(line, now, &race.sight);
    }
    if (race.state != RACE_RUNNING) {
        if (real) {
            if (race.state == RACE_FAULT) {
                /* 先把停车请求交给总线任务，再记录故障、更新显示。 */
                RaceIo_Stop();
                record_and_show_fault(&race, NULL, race.segment);
            } else {
                PiLink_Cancel();
                MotorBus_SetTolerant(false);
                Servo_Stop(); /* 已收车、无夹持，释放输出供下轮标定 */
                Servo_LockAll();
            }
        }
        release_request();
    }
}
