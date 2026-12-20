#include "debug_motion.h"
#include "race_io.h"
#include "debug_arm.h"
#include "console.h"
#include "board.h"
#include "motor_bus.h"
#include "attitude.h"
#include "robot_config.h"
#include <string.h>

/* Debug configuration is copied into each accepted action. */
static DriveSettings settings = {
    .lock = ROBOT_LOCK_GAINS, .turn = ROBOT_TURN_GAINS, .strafe_scale = 1.0f
};

/* 整表应用或冷启动时，台架定距和比赛使用相同的轮向、几何、保向和横移参数。
 * 旧 signs/scale/gain 仍可临时覆盖，不会自动写入 Flash。 */
void DebugMotion_Apply(const RaceConfig *cfg)
{
    unsigned i;
    RaceIo_Travel(cfg, &settings.travel);
    for (i = 0; i < 4; ++i) settings.polarity[i] = (int8_t)cfg->motor_sign[i];
    settings.strafe_scale = cfg->strafe_pct * 0.01f;
    settings.lock.kp = cfg->kp100 * 0.01f;
    settings.lock.kd = cfg->kd100 * 0.01f;
}

static const char *event_text(MotorEventKind kind)
{
    switch (kind) {
    case MOTOR_TIMEOUT: return "timeout";
    case MOTOR_REJECTED: return "rejected";
    case MOTOR_DRIVER_E2: return "driver_E2";
    case MOTOR_DRIVER_EE: return "driver_EE";
    case MOTOR_WHEELS_END: return "WHEELS scan ended";
    case MOTOR_HEARTBEAT: return "heartbeat needs 0 or 80..500 ms";
    case MOTOR_CHECK_FAILED: return "check Emm/scale/enable/encoder/fault";
    case MOTOR_TX: return "ERR ZDT tx";
    case MOTOR_CFG_TX: return "ERR CFG tx";
    case MOTOR_CFG_INVALID: return "ERR CFG invalid Emm reply";
    case MOTOR_CFG_TIMEOUT: return "ERR CFG timeout";
    case MOTOR_WHEEL: return "wheel";
    case MOTOR_NAV_NEED: return "ERR NAV need fresh yaw and gyro";
    case MOTOR_HOLD_NEED: return "ERR HOLD need fresh IMU";
    case MOTOR_LATE: return "ERR DRIVE late";
    case MOTOR_INVALID_FRAME: return "ERR DRIVE stale IMU/frame/tx";
    case MOTOR_MANUAL_ACTIVE: return "MANUAL active";
    case MOTOR_DRIVE_QUEUED: return "DRIVE queued; not arrival";
    case MOTOR_TX_LATCHED: return "ERR ZDT TX fault latched";
    case MOTOR_PORT: return "ERR ZDT port";
    case MOTOR_TX_STALLED: return "ERR ZDT TX stalled; stop NOT confirmed";
    case MOTOR_UART: return "ERR ZDT uart";
    case MOTOR_KEEP_TIMEOUT: return "ERR MANUAL keep timeout";
    case MOTOR_BAD_REPLY: return "ERR motor reply; stopping";
    case MOTOR_SHORT_REPLY: return "ERR short motor reply";
    case MOTOR_ALL_STOPPED: return "STOP frames sent; verify arm and wheels";
    case MOTOR_STOPPED: return "STOP frames sent; verify wheel speed";
    case MOTOR_EXPIRED: return "ERR ZDT expired";
    case MOTOR_BUSY: return "ERR ZDT busy";
    case MOTOR_JOG_QUEUED: return "JOG queued; not arrival";
    case MOTOR_JOG_TX: return "ERR JOG tx";
    case MOTOR_TURN_DONE: return "TURN done";
    case MOTOR_MOVE_DONE: return "MOVE done";
    case MOTOR_TRAVEL_FREE: return "TRAVEL free";
    case MOTOR_TRAVEL_LOCK: return "TRAVEL lock";
    case MOTOR_ENCODER_LOST: return "ERR DRIVE wheel feedback lost/stalled";
    case MOTOR_CONTROL_TIMEOUT: return "ERR DRIVE control timeout";
    case MOTOR_NAV_STALE: return "ERR NAV stale IMU";
    case MOTOR_NAV_DEVIATION: return "ERR NAV heading deviation";
    case MOTOR_TURN_REVERSED: return "ERR TURN wrong direction";
    case MOTOR_TURN_TIMEOUT: return "ERR TURN timeout";
    case MOTOR_TURN_STALLED: return "ERR TURN no progress";
    default: return "";
    }
}

void DebugMotion_Report(void)
{
    unsigned budget = 4;
    while (budget--) {
        MotorEvent e;
        uint32_t dropped;
        if (!MotorBus_Next(&e, &dropped)) return;
        if (dropped) Console_Print("ERR motor events lost=%lu\r\n", (unsigned long)dropped);
        if (e.kind == MOTOR_ARM) {
            DebugArm_Report(&e.arm);
        } else if (e.kind == MOTOR_TURN_DONE) {
            Console_Print("TURN done delta=%ld err=%ld\r\n",(long)e.delta_md,(long)e.error_md);
        } else if (e.kind == MOTOR_MOVE_DONE) {
            Console_Print("MOVE done goal=%u delta=%ld err=%ld dir=%c diameter=%ld scale=%u "
                          "ratio=%ld cross=%ld peak=%ld\r\n",
                          (unsigned)e.target_mm,(long)e.delta_md,(long)e.error_md,e.direction,
                          (long)e.diameter_um,(unsigned)e.strafe_pct,(long)e.ratio_milli,
                          (long)e.cross_mm,(long)e.peak_md);
        } else if (e.kind == MOTOR_TRAVEL_FREE || e.kind == MOTOR_TRAVEL_LOCK) {
            Console_Print("%s dir=%c rpm=%u peak=%ld delta=%ld\r\n", event_text(e.kind),
                          e.direction,(unsigned)e.rpm,(long)e.peak_md,(long)e.delta_md);
        } else if (e.kind == MOTOR_WHEEL) {
            Console_Print("WHEEL id=%u %s=%s%lu\r\n", (unsigned)e.reply.address,
                          e.reply.command == ZDT_SPEED ? "rpm" : "pos",
                          e.reply.negative ? "-" : "", (unsigned long)e.reply.magnitude);
        } else if (e.kind == MOTOR_REPLY && e.reply.command == 0x42U) {
            Console_Print("CFG id=%u microsteps=%u response=%u\r\n",
                          (unsigned)e.reply.address,(unsigned)(e.reply.magnitude>>8),
                          (unsigned)(e.reply.magnitude & 255U));
        } else if (e.kind == MOTOR_REPLY && e.reply.command == ZDT_OPTIONS) {
            unsigned v = (unsigned)e.reply.magnitude;
            Console_Print("ZDT id=%u cmd=1A raw=%u fw=%s closed=%u scale=%u step_md=%u\r\n",
                          (unsigned)e.reply.address,v,v&2U?"Emm":"X",(v>>2)&1U,
                          (v>>7)&1U,v&1U?900U:1800U);
        } else if (e.kind == MOTOR_REPLY) {
            Console_Print("ZDT id=%u cmd=%02X raw=%s%lu\r\n", (unsigned)e.reply.address,
                          (unsigned)e.reply.command, e.reply.negative ? "-" : "",
                          (unsigned long)e.reply.magnitude);
        } else if (e.reply.address) {
            static const char hex[] = "0123456789ABCDEF";
            char raw[24];
            unsigned i, n = 0;
            for (i = 0; i < e.rx_len; ++i) {
                if (i) raw[n++] = ' ';
                raw[n++] = hex[e.rx[i] >> 4];
                raw[n++] = hex[e.rx[i] & 15U];
            }
            raw[n] = '\0';
            Console_Print("ERR ZDT id=%u cmd=%02X %s rx=%s\r\n",
                          (unsigned)e.reply.address, (unsigned)e.reply.command,
                          event_text(e.kind), n ? raw : "-");
        } else Console_Print("%s\r\n",event_text(e.kind));
    }
}

static void report_nav(void)
{
    MotorNavigation nav = MotorBus_Navigation();
    HeadingSample s = Attitude_Heading();
    const char *mode = nav.mode == NAV_LOCK ? "lock" :
                       nav.mode == NAV_TURN ? "turn" :
                       nav.mode == NAV_MOVE ? "move" : "idle";
    Console_Print("NAV %s ok=%u yaw=%ld rate=%ld goal=%ld err=%ld out=%ld delta=%ld\r\n",
                  mode, (unsigned)Heading_Fresh(&s,Board_Millis()),
                  (long)(1000*s.yaw),(long)(1000*s.rate),(long)nav.report.goal_md,
                  (long)nav.report.error_md,(long)nav.report.output_mrpm,(long)nav.report.delta_md);
}

static bool number(const char *s, float *value)
{
    bool neg = *s=='-';
    uint32_t n;
    if (*s=='+' || neg) ++s;
    if (!Console_Number(s,3000,&n)) return false;
    *value = neg ? -(float)n : (float)n;
    return true;
}

static bool local_command(unsigned argc, char **v)
{
    unsigned i;
    if (argc==4 && !strcmp(v[0],"gain")) {
        uint32_t p,d;
        HeadingGains *gains;
        if (!strcmp(v[1],"lock")) gains = &settings.lock;
        else if (!strcmp(v[1],"turn")) gains = &settings.turn;
        else return false;
        if (!Console_Number(v[2],500,&p) || p<10U || !Console_Number(v[3],100,&d))
            return false;
        gains->kp = (float)p*0.01f;
        gains->kd = (float)d*0.01f;
        Console_Print("GAIN %s p100=%lu d100=%lu next run\r\n",v[1],(unsigned long)p,(unsigned long)d);
        return true;
    }
    if (argc==2 && !strcmp(v[0],"signs")) {
        if (strlen(v[1])!=4U || strspn(v[1],"+-")!=4U) return false;
        for (i=0;i<4;++i) settings.polarity[i] = v[1][i]=='+' ? 1 : -1;
        Console_Print("SIGNS FL FR RL RR %s RAM only\r\n",v[1]);
        return true;
    }
    if (argc==2 && !strcmp(v[0],"scale")) {
        uint32_t pct;
        if (!Console_Number(v[1],150,&pct) || pct<50U) return false;
        settings.strafe_scale = (float)pct * 0.01f;
        Console_Print("SCALE pct=%lu next run\r\n",(unsigned long)pct);
        return true;
    }
    if (argc==4 && !strcmp(v[0],"mix")) {
        ChassisVector cmd;
        Wheels w;
        if (!number(v[1],&cmd.x) || !number(v[2],&cmd.y) ||
            !number(v[3],&cmd.yaw) || !Chassis_Mix(cmd,3000,&w)) return false;
        Console_Print("MIX logical rpm FL=%d FR=%d RL=%d RR=%d no TX\r\n",
                      (int)w.rpm[0],(int)w.rpm[1],(int)w.rpm[2],(int)w.rpm[3]);
        return true;
    }
    return false;
}

static bool parse_drive(unsigned argc, char **v, DriveGoal *goal)
{
    static const char *const names[] = {"f","b","l","r","ccw","cw"};
    uint32_t amount = BENCH_POSITION_DEFAULT_PULSES;
    uint32_t rpm = 20U;
    unsigned i;
    if (argc < 2U || argc > 5U) return false;
    for (i = 0; i < sizeof(names)/sizeof(names[0]); ++i)
        if (!strcmp(v[1], names[i])) break;
    if (i == sizeof(names)/sizeof(names[0])) return false;
    goal->direction = (DriveDirection)i;
    if (!strcmp(v[0],"turn")) {
        if (argc != 4U || !Console_Number(v[2],180,&amount) ||
            !Console_Number(v[3],BENCH_TURN_MAX_RPM,&rpm)) return false;
        goal->mode = DRIVE_TURN;
        goal->degrees = (uint16_t)amount;
    } else if (!strcmp(v[0],"move")) {
        if ((argc != 4U && argc != 5U) || goal->direction > RIGHT ||
            !Console_Number(v[2],BENCH_MOVE_MAX_MM,&amount) || amount < 10U ||
            !Console_Number(v[3],BENCH_MANUAL_MAX_RPM,&rpm) || rpm < 5U)
            return false;
        goal->mode = DRIVE_MOVE;
        goal->distance_mm = (uint16_t)amount;
        goal->telemetry = true;
        if (argc == 5U) {
            if (!strcmp(v[4],"lock")) goal->lock = true;
            else if (strcmp(v[4],"live")) return false;
        }
    } else if (!strcmp(v[0],"manual")) {
        if (argc >= 3U && !Console_Number(v[2],BENCH_MANUAL_MAX_RPM,&rpm)) return false;
        goal->mode = DRIVE_MANUAL;
        goal->telemetry = argc == 4U;
        if (argc == 4U) {
            if (!strcmp(v[3],"lock")) goal->mode = DRIVE_LOCK;
            else if (strcmp(v[3],"live")) return false;
        }
    } else if (!strcmp(v[0],"step")) {
        if (argc > 3U || (argc == 3U && !Console_Number(v[2],BENCH_POSITION_MAX_PULSES,&amount)))
            return false;
        goal->mode = DRIVE_STEP;
        goal->pulses = (uint16_t)amount;
    } else {
        if (argc != 3U || !Console_Number(v[2],15,&rpm)) return false;
        if (!strcmp(v[0],"drive")) goal->mode = DRIVE_SPEED;
        else if (!strcmp(v[0],"hold")) goal->mode = DRIVE_HOLD;
        else return false;
    }
    goal->rpm = (uint16_t)rpm;
    return true;
}

bool DebugMotion_Command(unsigned argc, char **v, uint32_t now)
{
    static const struct { const char *key; uint8_t code; } reads[] = {
        {"ver",ZDT_VERSION},{"mv",ZDT_VOLTAGE},{"enc",ZDT_ENCODER},
        {"speed",ZDT_SPEED},{"pos",ZDT_POSITION},{"flags",ZDT_FLAGS},
        {"cfg",0x42U},{"homeflags",ZDT_HOME_FLAGS},{"opt",ZDT_OPTIONS},
        {"both",ZDT_BOTH_FLAGS},{"hb",ZDT_HEARTBEAT}
    };
    DriveGoal goal = {.mode = DRIVE_STEP};
    uint32_t id, pulses = BENCH_POSITION_DEFAULT_PULSES;
    unsigned i;
    if (argc == 1U && !strcmp(v[0],"stop")) {
        MotorBus_Stop();
        return true;
    }
    if (argc == 1U && !strcmp(v[0],"keep")) {
        MotorBus_Keep(now);
        return true;
    }
    if (argc == 1U && !strcmp(v[0],"nav")) {
        report_nav();
        return true;
    }
    if (local_command(argc,v)) return true;
    if (argc == 1U && !strcmp(v[0],"wheels")) return MotorBus_Scan(now);
    if (argc == 3U && !strcmp(v[0],"zdt") && Console_Number(v[1],255,&id)) {
        for (i = 0; i < sizeof(reads)/sizeof(reads[0]); ++i)
            if (!strcmp(v[2], reads[i].key)) return MotorBus_Query((uint8_t)id,reads[i].code,now);
        return false;
    }
    if ((argc == 3U || argc == 4U) && !strcmp(v[0],"jog") &&
        Console_Number(v[1],WHEEL_COUNT,&id) && (!strcmp(v[2],"+") || !strcmp(v[2],"-")) &&
        (argc == 3U || Console_Number(v[3],BENCH_POSITION_MAX_PULSES,&pulses)))
        return MotorBus_Jog((uint8_t)id, v[2][0]=='-', (uint16_t)pulses, now);

    return parse_drive(argc, v, &goal) && MotorBus_Drive(&goal, &settings, now);
}
