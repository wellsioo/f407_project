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
#include <math.h>

static struct {
    RaceConfig cfg;
    SegmentTest test;
    RunMode mode;
    unsigned number;
    char code[16];
    bool reserved, pending, abort, from_power;
} request;

static Race race;
/* 带柱巡航只在准备阶段请求一次 MAP。准备不产生舵机动作。
 * 使用者确认柱位才请求收回，再目视核实收回并单独发车。 */
static struct {
    ObstacleMap map;
    uint32_t since, started;
    unsigned axis;
    bool reading;
    bool requested, mapped, allow_stow, stow, retracting;
} survey;

static bool radar_output(int32_t width)
{
    uint16_t us[PWM_COUNT];
    const ServoLimit *s=&request.cfg.servo[SCANNER];
    return s->port==PWM_RADAR+1 && (Servo_Readback(us)&(1U<<PWM_RADAR)) &&
           us[PWM_RADAR]==width && !Servo_TimedBusy();
}
static RaceIo io;
static Rehearsal sim;
static bool armed, fault_latched;
static volatile unsigned standby;
static uint32_t screen_retry;
unsigned RaceApp_Standby(void) { return standby; }
static uint32_t reported_at, sim_at;
static char status[RACE_LINE_SIZE] = "RACE mode=- state=idle stage=- error=-";
static bool changed;
static char field_status[RACE_LINE_SIZE];
static Sight latest;
static unsigned required_frames;
static uint32_t last_report;

/* 实车流程由上位机确认启动并续期。每次准备都换编号。 */
#define RACE_HOST_LINK_MS 900U
static struct {
    uint32_t ticket, hash, last_ms;
    bool allowed, go, moving;
} remote;

bool RaceApp_FaultLatched(void) { return fault_latched; }
void RaceApp_ClearFaultLatch(void) { fault_latched = false; }

/* 观察和空跑不具备执行器权限。 */
static bool moves_hardware(RunMode mode)
{
    return mode == RUN_AUTO || mode == RUN_TRIAL || mode == RUN_BLIND || mode == RUN_CHASSIS;
}

static RaceIoMode io_mode(void)
{
    if (request.mode == RUN_CHASSIS) return RACE_IO_CHASSIS;
    return request.mode == RUN_BLIND ? RACE_IO_BLIND : RACE_IO_FULL;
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
    if (request.mode == RUN_CHASSIS) return "chassis";
    return request.mode == RUN_TRIAL ? "trial" : "auto";
}

static void record_and_show_fault(const Race *r, const char *err_override, MatchStage stage_override)
{
    const char *err = err_override ? err_override : (r ? r->error : NULL);
    uint8_t id = Fault_Id(err);
    if (!id || !strcmp(err, "canceled")) return;
    fault_latched = true;
    FaultLog_Record(r, err_override, stage_override);
    if (request.mode == RUN_CHASSIS) return;
    if (request.cfg.screen_port == 0) PiLink_SendFault(r, id);
    else Screen_ShowFault(&request.cfg, r ? r->match.code : NULL,
                          r ? r->match.actual.picked : 0U,
                          r ? r->match.actual.placed : 0U,
                          id, Match_StageName(err_override ? stage_override : r->segment));
}

static void publish_snapshot(const char *line, uint32_t now, const Sight *sight, const char *field)
{
    Runtime_Lock();
    strcpy(status, line);
    strcpy(field_status,field ? field : "");
    if (sight) latest = *sight;
    else latest.ticket = 0;
    changed = true;
    Runtime_Unlock();
    reported_at = now;
}

static void publish(const char *line, uint32_t now, const Sight *sight)
{
    publish_snapshot(line,now,sight,NULL);
}

void RaceApp_Report(bool force)
{
    char line[RACE_LINE_SIZE], field[RACE_LINE_SIZE];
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
    strcpy(field,field_status);
    sight = latest;
    needed = required_frames;
    changed = false;
    Runtime_Unlock();
    Console_Print("%s\r\n", line);
    if (field[0]) Console_Print("%s\r\n",field);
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
                    bool from_power, const SegmentTest *test, unsigned mount)
{
    TaskCode plan;
    bool has_code = mode != RUN_AUTO && mode != RUN_CHASSIS;
    const char *error = mode == RUN_CHASSIS ? RaceConfig_CheckRoute(c) :
                        observes(mode) ? RaceConfig_CheckBench(c) : RaceConfig_Check(c);
    if (RaceApp_Locked() || !MotorBus_Idle() || Servo_TimedBusy() ||
        Screen_State() == SCREEN_WAIT || error)
        return false;
    if (mode != RUN_DRY && !moves_hardware(mode) && !observes(mode)) return false;
    if ((mode==RUN_TRIAL || mode==RUN_BLIND || (mode==RUN_CHASSIS && !(test && test->survey))) &&
        !Servo_RadarClear((uint16_t)c->scan_in_us,(uint32_t)c->servo[SCANNER].wait_ms)) return false;
    if (has_code && !TaskCode_Parse(code, &plan)) return false;
    if ((mode == RUN_DRY && number > FROZEN_CAMERA) ||
        ((mode == RUN_TRIAL || mode == RUN_BLIND || observes(mode)) && (!number || number > 24))) return false;
    /* 只在最终发布时关调度，避免大块拷贝影响电机轮询。 */
    request.cfg = *c;
    memset(&request.test,0,sizeof(request.test));
    request.test.source.mount = (uint8_t)mount;
    if (test) {
        request.test = *test;
        /* 地图按实车 300×280 mm 的大边保守规划，兼容旧的 280 mm 档案。 */
        if (test->survey && request.cfg.body_mm<300) request.cfg.body_mm=300;
        if (test->from && test->from <= SITE_HOME2) request.cfg.zone = (int32_t)test->from;
        if (test->to && test->to <= SITE_HOME2) request.cfg.zone = (int32_t)test->to;
    }
    if (moves_hardware(mode)) remote.hash = RaceConfig_Hash(c);
    if (mode == RUN_CHASSIS) request.cfg.tolerant_mode = 0;
    request.from_power = from_power;
    request.mode = mode;
    request.number = number;
    if (has_code) memcpy(request.code, code, sizeof(request.code));
    Runtime_Lock();
    latest.ticket = 0;
    required_frames = (unsigned)c->stable_frames;
    request.abort = false;
    remote.allowed = remote.go = remote.moving = false;
    if (moves_hardware(mode)) {
        ++remote.ticket;
        if (!remote.ticket) ++remote.ticket;
    }
    survey.allow_stow = survey.stow = false;
    request.reserved = request.pending = true;
    Runtime_Unlock();
    return true;
}

bool RaceApp_Request(const RaceConfig *c, RunMode mode, unsigned number, const char *code)
{
    return reserve(c, mode, number, code, false, NULL, 0U);
}

bool RaceApp_RequestMounted(const RaceConfig *c, RunMode mode, unsigned mount)
{
    if (mount > 4U || (mode != RUN_CHASSIS && mode != RUN_AUTO)) return false;
    return reserve(c, mode, 0, NULL, false, NULL, mount);
}

static bool valid_test(const SegmentTest *t)
{
    return t && t->rpm >= 5U && t->rpm <= 200U && Drive_SourceValid(t->source) &&
           ((!t->pose_control && !t->turn_rpm) || (t->turn_rpm >= 5U && t->turn_rpm <= 200U));
}

bool RaceApp_Circuit(const RaceConfig *cfg, const SegmentTest *t)
{
    if (!valid_test(t) || t->from || t->to || t->advance) return false;
    if (t->survey) {
        const ServoLimit *s=&cfg->servo[SCANNER];
        if (s->port!=PWM_RADAR+1 || cfg->scan_in_us==cfg->scan_out_us ||
            cfg->scan_in_us<s->low || cfg->scan_in_us>s->high ||
            cfg->scan_out_us<s->low || cfg->scan_out_us>s->high) return false;
    }
    return reserve(cfg,RUN_CHASSIS,0,NULL,false,t,0U);
}

bool RaceApp_Segment(const RaceConfig *cfg, const SegmentTest *t)
{
    if (!valid_test(t) || t->survey || t->from < SITE_HOME1 || t->from > SITE_STORE ||
        t->to < SITE_HOME1 || t->to > SITE_STORE || t->from == t->to ||
        (t->from <= SITE_HOME2 && t->to <= SITE_HOME2)) return false;
    return reserve(cfg, RUN_CHASSIS, 0, NULL, false, t, 0U);
}

bool RaceApp_FromPower(const RaceConfig *cfg)
{
    return reserve(cfg, RUN_AUTO, 0, NULL, true, NULL, 0U);
}

bool RaceApp_Stow(uint32_t ticket)
{
    Runtime_Lock();
    bool ok = request.reserved && !request.abort && request.test.survey &&
              survey.allow_stow && ticket==remote.ticket;
    if (ok) {
        survey.allow_stow=false;
        survey.stow=true;
    }
    Runtime_Unlock();
    return ok;
}

bool RaceApp_Go(uint32_t ticket)
{
    bool accept;
    Runtime_Lock();
    accept = request.reserved && moves_hardware(request.mode) && !request.abort &&
             remote.allowed && ticket == remote.ticket;
    if (accept) {
        remote.allowed = false;
        remote.go = true;
        remote.last_ms = Board_Millis();
    }
    Runtime_Unlock();
    return accept;
}

bool RaceApp_Beat(uint32_t ticket)
{
    bool accept;
    uint32_t now;
    Runtime_Lock();
    now = Board_Millis();
    accept = request.reserved && moves_hardware(request.mode) && !request.abort &&
             remote.moving && ticket == remote.ticket && now - remote.last_ms < RACE_HOST_LINK_MS;
    if (accept) remote.last_ms = now;
    Runtime_Unlock();
    return accept;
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
    if (moves_hardware(request.mode) && request.mode != RUN_CHASSIS) Screen_Cancel();
    if (observes(request.mode) || request.test.survey) PiLink_Cancel();
    Runtime_Lock();
    request.reserved = false;
    Runtime_Unlock();
}

static unsigned leg_limit(const RaceConfig *c, unsigned rpm, bool inertial)
{
    float speed = 3.14159265f*c->diameter_um*rpm/(60.0f*c->ratio_milli);
    if (c->strafe_pct > 100) speed *= 100.0f/c->strafe_pct;
    return (unsigned)(speed * (inertial ? 5.0f : 20.0f)/25.0f)*25U;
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
    if (request.test.from) {
        const SegmentTest *t = &request.test;
        const RaceConfig *c = &request.cfg;
        /* 分段测试留出起停和通信时间。直线段上限按轮径、减速比及横移补偿换算。 */
        unsigned step = leg_limit(c, t->rpm, t->source.mode == LOC_IMU);
        Race_BeginSegment(&race,c,now,t->from,t->to,t->advance,step);
    } else if (request.mode == RUN_CHASSIS) {
        const SegmentTest *t = &request.test;
        Race_BeginChassis(&race, &request.cfg, now);
        if (t->survey) {
            race.map=survey.map;
            PiLink_Cancel();
        }
        if (t->rpm) {
            race.test_step_mm = leg_limit(&request.cfg,t->rpm,t->source.mode == LOC_IMU);
            if (race.test_step_mm < 25U) Race_Fail(&race,"trial");
        }
    }
    else if (request.mode == RUN_BLIND) Race_BeginBlind(&race, &request.cfg, now, trial, request.code);
    else Race_Begin(&race, &request.cfg, now, trial, request.code);
    if (request.mode == RUN_DRY) {
        Rehearsal_Init(&sim, request.code, request.number);
        sim_at = now - 25U;
    } else {
        RaceIo_StartMode(&io, &request.cfg, io_mode());
        /* 分段可以从已转向的工位接着跑。把本次上电的 IMU 读数换算为场地零度。 */
        io.initial.phase -= race.heading_deg;
        io.control_position = io.encoder_position = io.imu_position = race.position;
        io.source.mount = request.test.source.mount;
        if (io.mode == RACE_IO_CHASSIS) io.source.mode = request.test.source.mode;
        io.test_rpm = request.test.rpm;
        io.turn_rpm = request.test.turn_rpm;
        io.pose_control = request.test.pose_control;
    }
    reported_at = now - 200U;
}

static bool start_from_host(uint32_t now, bool ready)
{
    bool go;
    Runtime_Lock();
    go = remote.go && !request.abort && ready && now - remote.last_ms < RACE_HOST_LINK_MS;
    if (remote.go) reported_at = now - 300U;
    remote.go = false; /* 数据变旧时丢弃本次启动，不等 IMU 恢复后自行发车。 */
    remote.allowed = !go && ready && !request.abort;
    remote.moving = go;
    Runtime_Unlock();
    if (go) start(now);
    return go;
}

/* 逐段沿实际任务顺序预检，整张地图和外廓固定到本次启动。
 * 每次调度只推进一条虚拟指令，不经过 RaceIo 的执行入口。 */
static const char *survey_poll(uint32_t now, bool *ready)
{
    const RaceConfig *c=&request.cfg;
    const ServoLimit *s=&c->servo[SCANNER];
    bool stow;
    *ready=false;
    if (now-survey.started>=90000U) return "map_expired";
    if (!radar_output(survey.retracting ? c->scan_in_us : c->scan_out_us)) return "radar_pwm";
    /* 只读回三轴，不会为了试跑强制归零或驱动机械臂。 */
    if (survey.axis<ARM_AXES) {
        if (now-survey.started>=3000U) return "axis_offline";
        unsigned i=survey.axis;
        if (!survey.reading) {
            ArmRequest read={.action=ARM_READ,.id=(uint8_t)(i+5)};
            survey.reading=MotorBus_Arm(&read,now);
        } else {
            MotorOutcome out;
            if (!MotorBus_Result(&out)) return NULL;
            survey.reading=false;
            int32_t goal=i==ARM_ROTATE ? c->folded_rotate : i==ARM_LIFT ? c->safe_lift : c->folded_reach;
            if (out.reason!=MOTOR_ARM || out.arm.id!=i+5 || !out.ok) return "axis_offline";
            if (!(out.arm.valid&1U)) return "need_zero";
            if (out.arm.sample.rpm || Arm_Health(&out.arm.sample)!=ARM_OK ||
                out.arm.sample.ppr!=(uint32_t)c->axis[i].ppr ||
                fabs((double)out.arm.relative-goal)>c->start_tolerance) return "not_folded";
            ++survey.axis;
        }
        return NULL;
    }
    if (!survey.requested) {
        if (now-survey.started>3500U+(unsigned)s->wait_ms) return "pi_lost";
        if (!PiLink_Alive(now) || now-survey.started<(unsigned)s->wait_ms) return NULL;
        RaceOrder order={.action={.type=SCAN_MAP},.ticket=remote.ticket};
        if (!PiLink_Probe(&order,c->zone,now)) return "dispatch";
        survey.requested=true;
        survey.since=now;
        return NULL;
    }
    if (!survey.map.count) {
        RaceReply reply;
        if (now-survey.since>=(uint32_t)c->scan_ms) return "map_timeout";
        if (!PiLink_Alive(now)) return "pi_lost";
        if (!PiLink_Reply(&reply)) return NULL;
        if (reply.error) return reply.error;
        if (!reply.map.count || reply.ticket!=remote.ticket) return "map_empty";
        survey.map=reply.map;
        if (!Race_BeginChassis(&race,c,now)) return race.error;
        race.map=survey.map;
        race.test_step_mm=leg_limit(c,request.test.rpm,request.test.source.mode==LOC_IMU);
        if (race.test_step_mm<25U) return "trial";
        return NULL;
    }
    if (!survey.mapped) {
        const RaceOrder *o=Race_Next(&race,now);
        if (o) {
            RaceReply reply={.ticket=o->ticket};
            if (o->action.type!=DRIVE_LINE && o->action.type!=TURN_TO) return "dispatch";
            Race_Reply(&race,&reply,now);
        }
        if (race.state==RACE_FAULT) return race.error;
        if (race.state!=RACE_DONE) return NULL;
        survey.mapped=true;
        race.position=Route_Home(c);
        race.started=survey.started;
        Runtime_Lock();
        survey.allow_stow=true;
        Runtime_Unlock();
        reported_at=now-300U;
    }
    Runtime_Lock();
    stow=survey.stow && !request.abort;
    survey.stow=false;
    Runtime_Unlock();
    if (stow) {
        Servo_Configure(PWM_RADAR,(uint16_t)s->low,(uint16_t)s->high);
        bool ok=Servo_Hold(PWM_RADAR,(uint16_t)c->scan_in_us);
        Servo_LockAll();
        if (!ok) return "radar_pwm";
        survey.since=now;
        survey.retracting=true;
    }
    *ready=survey.retracting && now-survey.since>=(uint32_t)s->wait_ms;
    return NULL;
}

static void wait_chassis_command(uint32_t now)
{
    char line[RACE_LINE_SIZE];
    const SegmentTest *t = &request.test;
    const char *xy = t->source.mode==LOC_IMU ? Attitude_XYReady() : "off";
    bool ready = RaceIo_ReadyMode(RACE_IO_CHASSIS, now);
    if (t->source.mode==LOC_IMU && strcmp(xy,"ready")) ready=false;
    const char *phase=NULL;
    if (t->survey) {
        bool retracted;
        PiLink_Poll(now);
        const char *error=survey_poll(now,&retracted);
        if (error) {
            if (survey.reading) MotorBus_Abort();
            snprintf(line,sizeof(line),"RACE mode=chassis state=fault stage=survey error=%s survey=failed",error);
            publish(line,now,NULL);
            release_request();
            return;
        }
        ready=ready && retracted;
        phase=!survey.mapped ? "scan" : !survey.retracting ? "review" : !retracted ? "stowing" : "check";
    }
    if (start_from_host(now,ready)) return;
    if (now - reported_at >= 300U) {
        HeadingSample h = Attitude_Heading();
        snprintf(line,sizeof(line),
            "RACE mode=chassis state=armed stage=check ready=%u pi=0 imu=%u screen=off error=- zone=%ld hash=%lu ticket=%lu xy=%s face=left",
            (unsigned)ready,(unsigned)Heading_Fresh(&h,now),(long)request.cfg.zone,
            (unsigned long)remote.hash,(unsigned long)remote.ticket,xy);
        if (t->turn_rpm) {
            size_t n = strlen(line);
            snprintf(line+n,sizeof(line)-n," setup=%s-%u-%u-%u-%u",t->pose_control?"pose":"line",
                     (unsigned)t->rpm,(unsigned)t->turn_rpm,(unsigned)t->source.mode,(unsigned)t->source.mount);
        }
        if (t->from) {
            size_t n = strlen(line);
            snprintf(line+n,sizeof(line)-n," leg=%u-%u-%u-%u-%u-%u",
                     (unsigned)t->from,(unsigned)t->to,(unsigned)t->rpm,
                     (unsigned)t->source.mode,(unsigned)t->source.mount,(unsigned)t->advance);
        }
        if (phase) {
            char field[RACE_LINE_SIZE];
            size_t n=strlen(line);
            snprintf(line+n,sizeof(line)-n," survey=%s posts=%u maprun=%lu",phase,(unsigned)survey.map.count,(unsigned long)survey.started);
            if (survey.mapped) {
                race.state=RACE_IDLE;
                RaceStatus_Field(field,&race,"chassis",race.position,0,false,now);
                publish_snapshot(line,now,NULL,field);
            } else publish(line,now,NULL);
        } else publish(line,now,NULL);
    }
}

static void wait_race_command(uint32_t now)
{
    RaceIoMode mode = io_mode();
    bool direct = mode == RACE_IO_FULL && request.cfg.screen_port != 0;
    ScreenState screen = direct ? Screen_Poll(now) : SCREEN_IDLE;
    bool screen_ok = !direct || screen == SCREEN_VERIFIED ||
                     (request.cfg.tolerant_mode && screen == SCREEN_FAULT);
    bool ready = RaceIo_ReadyMode(mode, now) && screen_ok;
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
    if (start_from_host(now,ready)) return;
    standby = ready ? (unsigned)request.cfg.zone : 3U;
    if (now - reported_at >= 300U) {
        HeadingSample h = Attitude_Heading();
        char line[RACE_LINE_SIZE];
        snprintf(line, sizeof(line),
                 "RACE mode=%s state=armed stage=check ready=%u pi=%u imu=%u screen=%s error=- zone=%ld boot=%u hash=%lu ticket=%lu",
                 mode_name(), (unsigned)ready, (unsigned)(mode == RACE_IO_FULL && PiLink_Alive(now)),
                 (unsigned)(mode != RACE_IO_BLIND && Heading_Fresh(&h, now)),
                 mode != RACE_IO_FULL ? "off" : !direct ? "pi" : screen == SCREEN_VERIFIED ? "ok" :
                 screen == SCREEN_FAULT ? "warn" : "wait", (long)request.cfg.zone,
                 (unsigned)request.from_power, (unsigned long)remote.hash, (unsigned long)remote.ticket);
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
    bool pending, cancel, real, link_lost;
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
    link_lost = moves_hardware(request.mode) && remote.moving && now - remote.last_ms >= RACE_HOST_LINK_MS;
    Runtime_Unlock();
    real = moves_hardware(request.mode);
    if (pending) {
        armed = real;
        screen_retry = now;
        standby = request.from_power ? 3U : 0U;
        reported_at = now - 300U;
        if (request.test.survey) {
            survey.axis=0;
            survey.reading=false;
            survey.started=now;
            survey.requested=survey.mapped=survey.retracting=false;
            survey.map.count=0;
        }
        if (real && (!RaceIo_OpenMode(&request.cfg, io_mode(), now) ||
            (request.test.survey && !PiLink_Open((uint32_t)request.cfg.pi_baud,now)))) {
            record_and_show_fault(NULL, "ports", CHECK_ROBOT);
            publish("RACE mode=- state=fault stage=check error=ports err_code=E39 tol=0 warn=-", now, NULL);
            release_request();
            return;
        }
        if (!real) start(now);
    }
    if (cancel || link_lost) {
        if (armed) {
            record_and_show_fault(NULL, "canceled", CHECK_ROBOT);
            publish("RACE mode=- state=fault stage=check error=canceled err_code=E49 tol=0 warn=-", now, NULL);
            release_request();
            return;
        }
        Race_Fail(&race, link_lost ? "host_lost" : "canceled");
    }
    if ((real && io_mode() == RACE_IO_FULL) || observes(request.mode)) PiLink_Poll(now);
    if (armed) {
        if (request.mode == RUN_CHASSIS) wait_chassis_command(now);
        else wait_race_command(now);
        return;
    }
    if (race.state == RACE_RUNNING) {
        if (real) RaceIo_Poll(&io, &race, now);
        else if (observes(request.mode)) view_camera(now);
        else run_dry(now);
    }
    if (race.state != RACE_RUNNING || now - reported_at >= 200U) {
        RaceStatus_Format(line, &race, mode_name());
        if (real && (request.mode == RUN_CHASSIS || request.mode == RUN_AUTO) &&
            !strncmp(line, "RACE ", 5U)) {
            FieldPoint encoder = RaceIo_EncoderPosition(&io);
            FieldPoint imu;
            const char *issue = RaceIo_ImuPosition(&io, now, race.state != RACE_RUNNING, &imu);
            size_t used = strlen(line);
            int added = issue ?
                snprintf(line+used, sizeof(line)-used, " ex=%ld ey=%ld ixy=%s",
                         (long)encoder.x, (long)encoder.y, issue) :
                snprintf(line+used, sizeof(line)-used, " ex=%ld ey=%ld ix=%ld iy=%ld",
                         (long)encoder.x, (long)encoder.y, (long)imu.x, (long)imu.y);
            if (added < 0 || (size_t)added >= sizeof(line)-used) line[used] = '\0';
            if (request.mode == RUN_CHASSIS) {
                HeadingSample h = Attitude_Heading();
                FieldPoint pos = RaceIo_ControlPosition(&io);
                FieldPoint goal = race.order.ticket && race.order.action.type==DRIVE_LINE ?
                                  race.order.action.end : race.position;
                int target = race.order.ticket && race.order.action.type == TURN_TO ?
                             race.order.action.value : race.heading_deg;
                used = strlen(line);
                added = snprintf(line+used,sizeof(line)-used,
                    " ctl=%s src=%u px=%ld py=%ld gx=%ld gy=%ld",
                    io.pose_control ? "pose" : "line",(unsigned)io.source.mode,
                    (long)pos.x,(long)pos.y,(long)goal.x,(long)goal.y);
                if (added < 0 || (size_t)added >= sizeof(line)-used) line[used] = '\0';
                used = strlen(line);
                if (Heading_Fresh(&h,now) && h.generation == io.initial.generation) {
                    int angle = (int)roundf(10.0f*(h.phase - io.initial.phase));
                    added = snprintf(line+used,sizeof(line)-used," head10=%d aimdeg=%d",
                                     (angle%3600+3600)%3600,target);
                    if (added < 0 || (size_t)added >= sizeof(line)-used) line[used] = '\0';
                }
            }
        }
        if (request.mode == RUN_AUTO || request.mode == RUN_CHASSIS || request.mode == RUN_DRY) {
            char field[RACE_LINE_SIZE];
            HeadingSample h = Attitude_Heading();
            bool fresh = real && Heading_Fresh(&h,now) && h.generation == io.initial.generation;
            int32_t yaw_md = fresh ? (int32_t)roundf(1000.0f*Chassis_Wrap(h.phase-io.initial.phase)) : 0;
            RaceStatus_Field(field,&race,mode_name(),real ? RaceIo_ControlPosition(&io) : race.position,
                             yaw_md,fresh,now);
            publish_snapshot(line,now,&race.sight,field);
        } else publish(line,now,&race.sight);
    }
    if (race.state != RACE_RUNNING) {
        if (real) {
            if (race.state == RACE_FAULT) {
                /* 先把停车请求交给总线任务，再记录故障、更新显示。 */
                if (request.mode == RUN_CHASSIS) MotorBus_Abort();
                else RaceIo_Stop();
                record_and_show_fault(&race, NULL, race.segment);
            } else if (request.mode != RUN_CHASSIS) {
                PiLink_Cancel();
                MotorBus_SetTolerant(false);
                Servo_Stop(); /* 已收车、无夹持，释放输出供下轮标定 */
                Servo_LockAll();
            }
        }
        release_request();
    }
}
