#include "debug_motion.h"
#include "axis_pack.h"
#include "fixed_start.h"
#include "process_test.h"
#include "race_io.h"
#include "debug_arm.h"
#include "console.h"
#include "board.h"
#include "motor_bus.h"
#include "attitude.h"
#include "robot_config.h"
#include <string.h>

/* Debug configuration is copied into each accepted action. */
static uint16_t road_rpm;
static DriveSettings settings = {
    .lock = ROBOT_LOCK_GAINS, .turn = ROBOT_TURN_GAINS, .strafe_scale = 1.0f
};

/* 整表应用或冷启动时，台架定距和比赛使用相同的轮向、几何、保向和横移参数。
 * 旧 signs/scale/gain 仍可临时覆盖，不会自动写入 Flash。 */
void DebugMotion_Apply(const RaceConfig *cfg)
{
    unsigned i;
    settings.fine=cfg->road_mode!=0;
    road_rpm=settings.fine ? (uint16_t)cfg->travel_rpm : 0;
    RaceIo_Travel(cfg, &settings.travel);
    for (i = 0; i < 4; ++i) settings.polarity[i] = (int8_t)cfg->motor_sign[i];
    settings.strafe_scale = cfg->strafe_pct * 0.01f;
    settings.lock.kp = cfg->kp100 * 0.01f;
    settings.lock.ki = cfg->ki100 * 0.01f;
    settings.lock.kd = cfg->kd100 * 0.01f;
    settings.turn.kp = cfg->turn_kp100 * 0.01f;
    settings.turn.ki = cfg->turn_ki100 * 0.01f;
    settings.turn.kd = cfg->turn_kd100 * 0.01f;
}

static const char *source_name(PositionMode mode)
{
    return mode == LOC_IMU ? "imu" : mode == LOC_KALMAN ? "kf" : "enc";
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
    case MOTOR_CHECK_FAILED: return "check FWType/profile/scale/enable/encoder/fault";
    case MOTOR_TX: return "ERR ZDT tx";
    case MOTOR_CFG_TX: return "ERR CFG tx";
    case MOTOR_CFG_INVALID: return "ERR CFG invalid X/Emm reply";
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
    case MOTOR_SPIN_CONFIG: return "ERR SPIN need 16 microsteps and Receive";
    case MOTOR_SPIN_FAULT: return "ERR SPIN feedback/direction/timeout";
    case MOTOR_TURN_DONE: return "TURN done";
    case MOTOR_MOVE_DONE: return "MOVE done";
    case MOTOR_TRAVEL_FREE: return "TRAVEL free";
    case MOTOR_TRAVEL_LOCK: return "TRAVEL lock";
    case MOTOR_ENCODER_LOST: return "ERR DRIVE wheel feedback lost/stalled";
    case MOTOR_CONTROL_TIMEOUT: return "ERR DRIVE control timeout";
    case MOTOR_NAV_STALE: return "ERR NAV stale IMU";
    case MOTOR_XY_INVALID: return "ERR LOC invalid";
    case MOTOR_XY_DISAGREE: return "ERR LOC disagree";
    case MOTOR_XY_LIMIT: return "ERR LOC limit";
    case MOTOR_STOP_TIMEOUT: return "ERR MOVE stop_verify_timeout";
    case MOTOR_POSE_LOST: return "ERR MOVE pose_lost";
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
            ProcessTest_ArmProgress(&e.arm);
            DebugArm_Report(&e.arm);
        } else if (e.kind == MOTOR_SPIN_BEGIN || e.kind == MOTOR_SPIN_END) {
            Console_Print("SPIN %s id=%u dir=%c turns=%u rpm=%u ppr=%u pos=%s%lu\r\n",
                          e.kind == MOTOR_SPIN_BEGIN ? "begin" : "end",
                          (unsigned)e.reply.address,e.direction,(unsigned)e.spin_turns,
                          (unsigned)e.rpm,(unsigned)e.spin_ppr,e.reply.negative ? "-" : "",
                          (unsigned long)e.reply.magnitude);
        } else if (e.kind == MOTOR_TURN_DONE) {
            Console_Print("TURN done delta=%ld err=%ld\r\n",(long)e.delta_md,(long)e.error_md);
        } else if (e.kind == MOTOR_MOVE_DONE) {
            XYResult xy = {.status="off"};
            if (e.source.mode != LOC_KALMAN) xy = Attitude_EndMoveXY();
            Console_Print("MOVE done goal=%u delta=%ld err=%ld dir=%c diameter=%ld scale=%u "
                          "ratio=%ld cross=%ld peak=%ld xy=%s ix=%ld iy=%ld rawx=%ld rawy=%ld ms=%lu maxcross=%ld "
                          "loc=%s mount=%u rpm=%u wheel=%ld wcross=%ld line=%u auto=%u\r\n",
                          (unsigned)e.target_mm,(long)e.delta_md,(long)e.error_md,e.direction,
                          (long)e.diameter_um,(unsigned)e.strafe_pct,(long)e.ratio_milli,
                          (long)e.cross_mm,(long)e.peak_md,xy.status,(long)xy.x,(long)xy.y,
                          (long)xy.raw_x,(long)xy.raw_y,(unsigned long)xy.ms,(long)e.max_cross_mm,
                          source_name(e.source.mode), (unsigned)e.source.mount,(unsigned)e.rpm,
                          (long)e.wheel_delta_mm,(long)e.wheel_cross_mm,(unsigned)e.line_xy,(unsigned)e.automatic);
        } else if (e.kind == MOTOR_TRAVEL_FREE || e.kind == MOTOR_TRAVEL_LOCK) {
            Console_Print("%s dir=%c rpm=%u peak=%ld delta=%ld cross=%ld maxcross=%ld loc=%s\r\n", event_text(e.kind),
                          e.direction,(unsigned)e.rpm,(long)e.peak_md,(long)e.delta_md,
                          (long)e.cross_mm,(long)e.max_cross_mm,source_name(e.source.mode));
        } else if (e.kind == MOTOR_OVERLOAD) {
            Console_Print("ERR DRIVE overload id=%u ma=%lu\r\n",e.reply.address,(unsigned long)e.reply.magnitude);
        } else if (e.kind == MOTOR_WHEEL) {
            Console_Print("WHEEL id=%u %s=%s%lu\r\n", (unsigned)e.reply.address,
                          e.reply.command == ZDT_PHASE_MA ? "ma" : e.reply.command == ZDT_SPEED ? "rpm" : "pos",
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
        } else if (e.kind==MOTOR_REPLY && e.reply.address<=7 &&
                   (e.reply.command==ZDT_POSITION || e.reply.command==ZDT_SPEED)) {
            ZdtReply norm=e.reply;
            bool x=Axes_X(norm.address);
            if (x && !zdt_normalize_x(&norm)) { Console_Print("ERR ZDT overflow\r\n"); continue; }
            const char *sign=norm.negative ? "-" : "";
            Console_Print("ZDT id=%u cmd=%02X raw=%s%lu norm=%s%lu fw=%s\r\n",
                norm.address,norm.command,sign,(unsigned long)e.reply.magnitude,
                sign,(unsigned long)norm.magnitude,x ? "X" : "Emm");
        } else if (e.kind == MOTOR_REPLY) {
            Console_Print("ZDT id=%u cmd=%02X raw=%s%lu\r\n", (unsigned)e.reply.address,
                          (unsigned)e.reply.command, e.reply.negative ? "-" : "",
                          (unsigned long)e.reply.magnitude);
        } else if (e.kind == MOTOR_STOP_TIMEOUT) {
            Console_Print("ERR MOVE stop_verify_timeout id=%u check=%s\r\n",
                          (unsigned)e.reply.address,e.reply.command==ZDT_SPEED ? "rpm" : "pos");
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
    Console_Print("NAV %s ok=%u yaw=%ld rate=%ld goal=%ld err=%ld out=%ld delta=%ld xy=%s "
                  "i_mrpm=%ld cross=%ld maxcross=%ld line=%u along=%ld trim=%ld loc=%s lateral=%u wheel=%ld\r\n",
                  mode, (unsigned)Heading_Fresh(&s,Board_Millis()),
                  (long)(1000*s.yaw),(long)(1000*s.rate),(long)nav.report.goal_md,
                  (long)nav.report.error_md,(long)nav.report.output_mrpm,(long)nav.report.delta_md,
                  Attitude_XYReady(),(long)nav.report.integral_mrpm,
                  (long)nav.report.sampled_cross_mm,(long)nav.report.max_cross_mm,
                  (unsigned)(nav.mode!=NAV_IDLE && nav.line_xy),
                  (long)nav.report.along_mm,(long)nav.report.trim_mrpm,
                  nav.mode==NAV_IDLE ? "-" : source_name(nav.source.mode),(unsigned)nav.lateral,
                  (long)nav.report.wheel_delta_mm);
    if (nav.report.kf_frames) {
        const DriveReport *r = &nav.report;
        Console_Print("KF frames=%lu x=%ld y=%ld yaw_md=%ld imu_md=%ld wheel_md=%ld\r\n",
                      (unsigned long)r->kf_frames,(long)r->kf_x_mm,(long)r->kf_y_mm,
                      (long)r->kf_yaw_md,(long)r->imu_yaw_md,(long)r->wheel_yaw_md);
    }
    if (nav.observer_mount && nav.distance_valid) {
        const char *state = nav.observer_status ? "last" : "live";
        XYResult imu = {.status=nav.observer_status, .x=nav.observer_x, .y=nav.observer_y};
        int32_t along = nav.distance_reverse ? -nav.distance_along_mm : nav.distance_along_mm;
        int32_t x = nav.lateral ? nav.distance_cross_mm : along;
        int32_t y = nav.lateral ? along : nav.distance_cross_mm;
        if (!imu.status) imu = Attitude_ObservedXY(false, Board_Millis(), nav.observer_mount, 0.0f);
        if (!strcmp(imu.status,"live"))
            Console_Print("DXY %s ex=%ld ey=%ld ix=%ld iy=%ld\r\n",
                          state,(long)x,(long)y,(long)imu.x,(long)imu.y);
        else
            Console_Print("DXY %s ex=%ld ey=%ld xy=%s\r\n",state,(long)x,(long)y,imu.status);
    }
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
    if ((argc==4 || argc==5) && !strcmp(v[0],"gain")) {
        uint32_t p,ki=0,d;
        HeadingGains *gains;
        if (!strcmp(v[1],"lock")) gains = &settings.lock;
        else if (!strcmp(v[1],"turn")) gains = &settings.turn;
        else return false;
        /* 旧格式 P D 仍表示关闭积分。新格式 P I D，均放大 100 倍。 */
        if (!Console_Number(v[2],2000,&p) || !p || !Console_Number(v[argc-1],1000,&d) ||
            (argc==5 && !Console_Number(v[3],500,&ki)))
            return false;
        gains->kp = (float)p*0.01f;
        gains->ki = (float)ki*0.01f;
        gains->kd = (float)d*0.01f;
        Console_Print("GAIN %s p100=%lu i100=%lu d100=%lu next run\r\n",v[1],
                      (unsigned long)p,(unsigned long)ki,(unsigned long)d);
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
    bool loc_move = !strcmp(v[0],"locmove"), loc_manual = !strcmp(v[0],"locmanual");
    if (argc < 2U || argc > 6U) return false;
    for (i = 0; i < sizeof(names)/sizeof(names[0]); ++i)
        if (!strcmp(v[1], names[i])) break;
    if (i == sizeof(names)/sizeof(names[0])) return false;
    goal->direction = (DriveDirection)i;
    /* 独立命令名防止旧固件忽略定位参数后按普通手动速度运行。 */
    if (loc_move || loc_manual) {
        uint32_t mount;
        unsigned index = loc_move ? 4U : 3U;
        if (argc!=index+2U || goal->direction>RIGHT ||
            !Console_Number(v[index-1U],BENCH_MANUAL_MAX_RPM,&rpm) || !rpm ||
            !Console_Number(v[index+1U],4U,&mount)) return false;
        if (!strcmp(v[index],"imu")) goal->source.mode=LOC_IMU;
        else if (!strcmp(v[index],"kf")) goal->source.mode=LOC_KALMAN;
        else if (strcmp(v[index],"enc")) return false;
        if (goal->source.mode==LOC_IMU && !mount) return false;
        goal->source.mount=(uint8_t)mount;
        goal->mode=loc_move ? DRIVE_MOVE : DRIVE_LOCK;
        goal->lock=goal->telemetry=goal->line_xy=true;
        if (loc_move) {
            /* RoadDesk visual corrections use the same fine stop as move, down to 1 mm. */
            uint32_t minimum = Axes_Road() && goal->source.mode == LOC_KALMAN ? 1U : 10U;
            if (!Console_Number(v[2],BENCH_MOVE_MAX_MM,&amount) || amount<minimum || rpm<5U) return false;
            goal->distance_mm=(uint16_t)amount;
        }
    } else if (!strcmp(v[0],"turn")) {
        if (argc != 4U || !Console_Number(v[2],BENCH_TURN_MAX_DEG,&amount) ||
            !Console_Number(v[3],BENCH_TURN_MAX_RPM,&rpm)) return false;
        goal->mode = DRIVE_TURN;
        goal->degrees = (uint16_t)amount;
    } else if (!strcmp(v[0],"move")) {
        if (argc < 4U || argc > 6U || goal->direction > RIGHT ||
            !Console_Number(v[2],BENCH_MOVE_MAX_MM,&amount) || amount < (Axes_Road() ? 1U : 10U) ||
            !Console_Number(v[3],BENCH_MANUAL_MAX_RPM,&rpm) || rpm < 5U)
            return false;
        goal->mode = DRIVE_MOVE;
        goal->distance_mm = (uint16_t)amount;
        goal->telemetry = true;
        if (argc >= 5U) {
            if (!strcmp(v[4],"lock")) goal->lock = true;
            else if (!strcmp(v[4],"xy") && (i==LEFT || i==RIGHT)) goal->line_xy = goal->lock = true;
            else if (strcmp(v[4],"live")) return false;
        }
        if (argc == 6U) {
            uint32_t mount;
            if (!Console_Number(v[5],4U,&mount) || !mount) return false;
            goal->source.mount = (uint8_t)mount;
        }
    } else if (!strcmp(v[0],"manual")) {
        if (argc>4U) return false;
        if (argc >= 3U && !Console_Number(v[2],BENCH_MANUAL_MAX_RPM,&rpm)) return false;
        goal->mode = DRIVE_MANUAL;
        goal->telemetry = argc == 4U;
        if (argc == 4U) {
            if (!strcmp(v[3],"lock")) goal->mode = DRIVE_LOCK;
            else if (!strcmp(v[3],"xy") && (i==LEFT || i==RIGHT)) { goal->mode = DRIVE_LOCK; goal->line_xy = true; }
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
    if (argc==1U && !strcmp(v[0],"wheelorigin")) { FixedStart_ReportWheels(); return true; }
    if (argc == 1U && !strcmp(v[0],"nav")) {
        report_nav();
        return true;
    }
    if (argc == 2U && !strcmp(v[0],"xy")) {
        bool begin = !strcmp(v[1],"start"), finish = !strcmp(v[1],"end");
        XYResult result;
        if (!begin && !finish && strcmp(v[1],"read")) return false;
        if (begin && !MotorBus_Idle()) {
            Console_Print("IMUXY xy=busy\r\n");
            return true;
        }
        result = Attitude_ManualXY(begin,finish);
        Console_Print("IMUXY xy=%s ms=%lu rawx=%ld rawy=%ld vx=%ld vy=%ld ix=%ld iy=%ld px=%ld py=%ld\r\n",
                      result.status,(unsigned long)result.ms,(long)result.raw_x,(long)result.raw_y,
                      (long)result.vx,(long)result.vy,(long)result.x,(long)result.y,
                      (long)result.peak_x,(long)result.peak_y);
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

    if (argc == 5U && !strcmp(v[0],"spin")) {
        uint32_t turns, rpm;
        if (!Console_Number(v[1],WHEEL_COUNT,&id) || (strcmp(v[2],"+") && strcmp(v[2],"-")) ||
            !Console_Number(v[3],20U,&turns) || !Console_Number(v[4],BENCH_MANUAL_MAX_RPM,&rpm))
            return false;
        return MotorBus_Spin((uint8_t)id,v[2][0]=='-',(uint8_t)turns,(uint16_t)rpm,now);
    }

    if (!parse_drive(argc, v, &goal)) return false;
    if (Axes_Road() && road_rpm && goal.rpm>road_rpm) {
        Console_Print("ERR DRIVE speed max=%u\r\n",road_rpm);
        return true;
    }
    if (goal.source.mode == LOC_IMU || (goal.mode == DRIVE_MOVE && goal.source.mode == LOC_ENCODER)) {
        const char *error;
        if (!MotorBus_Idle()) return false;
        error = Attitude_BeginMoveXY();
        if (error && goal.source.mode == LOC_IMU) {
            Console_Print("ERR LOC %s\r\n",error);
            return true;
        }
    }
    return MotorBus_Drive(&goal, &settings, now);
}
