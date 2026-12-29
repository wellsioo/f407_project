/* 使用 test_bench.c 的虚拟寄存器和 IRQ 工具。控制器及任务流程全部运行
 * 正式代码。只在串口的另一端代替电机、姿态模块和 Pi，不打开真实 COM 口。 */
#include "race_app.h"
#include "arm_fold.h"
#include "process_test.h"
#include "pi_link.h"
#include <math.h>

static int wheel_rpm[5];
static unsigned lag_ms;
static double actual_rpm[5];
static unsigned stopped_lines;
static double encoder[8], arm_target[8];
static int arm_rpm[8];
static char queued_reply[256];
static uint32_t reply_at;
static unsigned long pending_ticket;
static bool full_timing;
static unsigned motor_moves, shown, frame_number, last_arm_speed;
static bool drop_encoder, suppress_pong, lateral_error;
static bool saw_reverse_trim;
typedef enum { STOP_NORMAL, STOP_NOISY_RPM, STOP_CREEP, STOP_RPM_RECOVERS } StopFeedback;
static StopFeedback stop_feedback;
static bool reverse_started, first_recheck, started_right;
static unsigned recheck_speeds, recheck_positions;
static unsigned stopped_axes;
static unsigned simulated_zone = 1;
static Port display_port = PORT_SCREEN;
static bool pi_display;
static uint32_t turntable_wait_ms;
static unsigned raw_windows;
static unsigned fold_moves[ARM_AXES + 1U], fold_move_count;
static bool watch_fold_order;
static int rotate_stop_offset;
static bool process_recovery_speed;
static bool watch_chassis_only;
static bool watch_process_only, process_vision_offset, wrong_recheck;
static unsigned rotate_residual_reads;

static unsigned virtual_x, last_arm_accel;
static void virtual_motor(void)
{
    size_t n = drain(PORT_MOTOR);
    size_t sent_length = n;
    uint8_t reply[37] = {0};
    unsigned i, id;
    int32_t pos;
    uint32_t value;
    if (!n) return;
    id = bytes[0];
    if (watch_chassis_only) assert(id <= 4);
    if (id == 0) {
        unsigned seen=0;
        for (size_t off=0;off<n;) {
            assert(bytes[off+1]==0xAA && !bytes[off+2]);
            size_t end=off+bytes[off+3];
            assert(end<=n && end>off+4 && bytes[end-1]==0x6B);
            off+=4;
            while (off<end-1) {
                uint8_t *p=bytes+off;
                i=p[0];
                assert(i>=1 && i<=4 && !(seen&(1U<<i)));
                seen|=1U<<i;
                bool x=(virtual_x&(1U<<(i-1)))!=0;
                if (watch_process_only) assert(p[1]!=0xF6);
                if (p[1]==0xFE) { wheel_rpm[i]=0; off+=5; }
                else {
                    assert(p[1]==0xF6);
                    int speed=x ? (p[5]*256+p[6])/10 : p[3]*256+p[4];
                    wheel_rpm[i]=(p[2] ? -1 : 1)*speed;
                    off+=x ? 9 : 8;
                }
                assert(off<end && bytes[off-1]==0x6b);
            }
            assert(off+1==end);
            off=end;
        }
        assert(seen==30U);
        if (stop_feedback != STOP_NORMAL) {
            if (wheel_rpm[1]<0 && wheel_rpm[2]>0) reverse_started=true;
            if (wheel_rpm[1]>0 && wheel_rpm[2]>0) started_right=true;
        }
        return;
    }
    assert(id <= 7);
    bool x=(virtual_x&(1U<<(id-1)))!=0;
    reply[0] = (uint8_t)id;
    reply[1] = bytes[1];
    switch (bytes[1]) {
    case 0x27: n=5; reply[2]=1; reply[3]=244; break; /* 500 mA */
    case 0x31:
        n=5; value=(uint16_t)(int32_t)round(encoder[id]);
        reply[2]=(uint8_t)(value>>8); reply[3]=(uint8_t)value; break;
    case 0x16: n = 7; break;
    case 0x1A: n = 4; reply[2] = x ? 4 : 6; break;
    case 0x3C:
        n = 5;
        reply[2] = 3;
        reply[3] = (id >= 5 && arm_rpm[id]) ? 1 : 3;
        if (id==1 && reverse_started && !started_right && !wheel_rpm[1]) first_recheck=true;
        break;
    case 0x42:
        if (x) {
            n=37; reply[2]=37; reply[3]=24; reply[5]=1; reply[6]=2;
            reply[10]=16; reply[25]=1;
            break;
        }
        memcpy(reply, emm_config, sizeof(emm_config));
        reply[0] = reply[20] = (uint8_t)id;
        n = 33;
        break;
    case 0x35:
        n = 6;
        if (id <= 4) {
            int speed=lag_ms ? (int)round(actual_rpm[id]) : wheel_rpm[id];
            if (id==1 && first_recheck && !started_right && stop_feedback!=STOP_NORMAL) {
                ++recheck_speeds;
                if (stop_feedback==STOP_RPM_RECOVERS) speed=recheck_speeds<=2 ? -11 : 0;
                else speed=-1;
            }
            reply[2] = speed < 0;
            reply[4] = (uint8_t)abs(speed);
        } else {
            int rpm = arm_rpm[id];
            if (id==5 && rotate_residual_reads) { --rotate_residual_reads; rpm = 1; }
            reply[2] = rpm < 0;
            reply[3] = (uint8_t)(abs(rpm) >> 8);
            reply[4] = (uint8_t)abs(rpm);
        }
        break;
    case 0x36:
        if (drop_encoder && id == 3 && wheel_rpm[id]) return;
        pos = (int32_t)round(encoder[id]);
        if (id==1 && first_recheck && !started_right && stop_feedback!=STOP_NORMAL) {
            ++recheck_positions;
            if (stop_feedback==STOP_CREEP) pos -= 110*(int32_t)recheck_positions;
        }
        if (x) pos=(int32_t)lround(pos*3600.0/65536.0);
        value = (uint32_t)labs(pos);
        reply[2] = pos < 0;
        for (i = 0; i < 4; ++i) reply[6-i] = (uint8_t)(value >> (8*i));
        n = 8;
        break;
    case 0xFD: ;
        /* 以指令速度积分位置。这里不模拟负载、摩擦或加速曲线。 */
        unsigned at=x ? 9 : 6;
        assert(id>=5 && n==at+7 && bytes[at+4]==2 && !bytes[at+5]);
        pos = 0;
        for (i=at;i<at+4;i++) pos=pos*256+bytes[i];
        assert(!arm_rpm[id] && pos > 0);
        last_arm_accel=bytes[5];
        last_arm_speed = x ? (bytes[7]*256+bytes[8])/10 : bytes[3]*256+bytes[4];
        if (watch_process_only) {
            const unsigned requested[] = {90,10,25};
            if (id==5 && process_recovery_speed && last_arm_speed==ARM_MIN_RPM) {
                process_recovery_speed=false;
                rotate_stop_offset=-266; /* 补位后仍差约 13 脉冲。 */
            }
            else assert(last_arm_speed == requested[id-5]);
        }
        if (watch_fold_order) {
            assert(fold_move_count < sizeof(fold_moves)/sizeof(fold_moves[0]));
            fold_moves[fold_move_count++] = id;
        }
        arm_target[id] = encoder[id] + (bytes[2] ? -pos : pos) * 65536.0 / (x ? 3600 : 3200);
        if (full_timing) arm_rpm[id] = (bytes[2] ? -1 : 1) * (int)last_arm_speed;
        else {
            encoder[id] = arm_target[id];
            if (id == 5 && rotate_stop_offset) {
                encoder[id] += bytes[2] ? -rotate_stop_offset : rotate_stop_offset;
                rotate_stop_offset = 0;
            }
        }
        ++motor_moves;
        n = 4;
        reply[2] = 2;
        break;
    case 0xFE:
        stopped_axes |= 1U << id;
        if (id <= 4) wheel_rpm[id] = 0;
        else arm_rpm[id] = 0;
        return;
    default: assert(0);
    }
    if (x && bytes[1]==0x35) {
        unsigned speed=(reply[3]*256U+reply[4])*10U;
        reply[3]=(uint8_t)(speed>>8); reply[4]=(uint8_t)speed;
    }
    reply[n-1] = 0x6b;
    peripheral_reply(PORT_MOTOR, sent_length, reply, n);
}

static void pi_answer(const char *body)
{
    char msg[320];
    int n = snprintf(msg, sizeof(msg), "%s*%04X\n", body, (unsigned)PiLink_Crc(body));
    assert(n > 0 && n < (int)sizeof(msg));
    inject(PORT_PI, msg, (size_t)n);
}

static void virtual_pi(void)
{
    char *p, *next;
    static char last_target[48];
    static int still;
    static uint32_t raw_ready;
    if (queued_reply[0] && tick >= reply_at) {
        pi_answer(queued_reply);
        queued_reply[0] = 0;
    }
    if (!drain(PORT_PI)) return;
    p = (char *)bytes;
    while (*p) {
        char verb[16], kind[16], where[16], out[256];
        unsigned long ticket, nonce;
        unsigned slot, color, batch, delay = 0;
        char *star = strchr(p, '*');
        next = strchr(p, '\n');
        assert(star && next && next == star+5);
        *star++ = 0;
        *next++ = 0;
        assert(strtoul(star, NULL, 16) == PiLink_Crc(p));
        assert(sscanf(p, "Q %lu %15s", &ticket, verb) == 2);
        if (ticket && queued_reply[0] && ticket == pending_ticket) {
            p = next;
            continue;
        }
        if (!strcmp(verb,"PING")) {
            assert(sscanf(p, "Q 0 PING %lu", &nonce) == 1);
            if (suppress_pong) { p = next; continue; }
            sprintf(out, "R 0 PONG %lu", nonce);
        } else if (!strcmp(verb,"MAP")) {
            /* 无效校验、过期编号、另一启停区和残缺地图都必须被拒绝。 */
            const char junk[] = "R 1 MAP 1 0*0000\n";
            inject(PORT_PI, junk, sizeof(junk)-1);
            sprintf(out, "R %lu ERR radar", ticket-1);
            pi_answer(out);
            unsigned zone;
            assert(sscanf(p, "Q %lu MAP %u", &ticket, &zone) == 2 && zone == simulated_zone);
            sprintf(out, "R %lu MAP %u 0", ticket, 3-zone);
            pi_answer(out);
            sprintf(out, "R %lu MAP %u 2 1200 1200", ticket, zone);
            pi_answer(out);
            sprintf(out, "R %lu MAP %u 1 1200 1200", ticket, zone);
            delay = 2400;
        } else if (!strcmp(verb,"QR")) {
            sprintf(out, "R %lu QR 156+123+516+231", ticket);
            delay = 75;
        } else if (!strcmp(verb,"SHOW")) {
            assert(pi_display);
            ++shown;
            if (shown == 26) assert(strstr(p, "156+123+516+231 12 12 finish"));
            delay = 15;
            sprintf(out, "R %lu SHOWN", ticket);
        } else {
            assert(sscanf(p, "Q %lu WATCH %15s %15s %u %u %u",
                          &ticket, kind, where, &slot, &color, &batch) == 6);
            if (strcmp(last_target, strstr(p, "WATCH"))) {
                strcpy(last_target, strstr(p, "WATCH"));
                still = 0;
                raw_ready = tick;
                if (!strcmp(where,"raw")) {
                    ++raw_windows;
                    raw_ready += turntable_wait_ms;
                }
            }
            delay = 34;
            int dx=0;
            if (wrong_recheck && !strcmp(kind,"slot")) color=2;
            if (watch_process_only) {
                assert(!strcmp(where,"process") && slot==2);
                if (process_vision_offset && !strcmp(kind,"aim")) {
                    dx=8;
                    process_vision_offset=false;
                }
            }
            sprintf(out, "R %lu OBS %u 20 99 %u %u %d 0 %d", ticket, ++frame_number,
                    color, slot, dx, !full_timing || (tick >= raw_ready && ++still >= 3));
        }
        if (full_timing && delay) {
            pending_ticket = ticket;
            strcpy(queued_reply, out);
            reply_at = tick + delay;
        } else pi_answer(out);
        p = next;
    }
}

static void (*binary_peer)(void);
/* 空场分段测试用 100 Hz 理想惯导。对轮速求差，避免每帧加速度取整产生累计偏置。 */
static bool inertial_peer;
static int prior_x, prior_y;
static bool check_live_xy, saw_lateral_xy;
static bool drift_observer;
static void virtual_accel(void)
{
    uint8_t frame[11]={0x55,0x51,0,0,0,0,0,8,0,0,0};
    const double scale=76.0*3.14159265/240.0*2048.0/98.0665;
    int vx=(int)round((wheel_rpm[1]-wheel_rpm[2]+wheel_rpm[3]-wheel_rpm[4])*scale);
    int vy=(int)round((-wheel_rpm[1]-wheel_rpm[2]+wheel_rpm[3]+wheel_rpm[4])*scale/1.10);
    uint16_t ax=(uint16_t)(vx-prior_x), ay=(uint16_t)(vy-prior_y);
    /* 长距离只读对照中注入 X 加速度偏置，不能因此中止编码器控制。 */
    if (drift_observer && wheel_rpm[1]>0 && wheel_rpm[2]>0) ax+=4U;
    prior_x=vx;
    prior_y=vy;
    frame[2]=(uint8_t)ax; frame[3]=(uint8_t)(ax>>8);
    frame[4]=(uint8_t)ay; frame[5]=(uint8_t)(ay>>8);
    for (int j=0;j<10;++j) frame[10]+=frame[j];
    inject(PORT_IMU,frame,sizeof(frame));
}

/* 轮向 +-+-。由四轮实际命令反算角速度，闭环测试跨过 IMU 的 ±180° 边界。 */
static double virtual_yaw;
static bool freeze_yaw;
static void virtual_heading(void)
{
    double rate = -(wheel_rpm[1]+wheel_rpm[2]+wheel_rpm[3]+wheel_rpm[4])*1.5*76.0/429.134;
    uint8_t frame[11]={0x55,0,0,0,0,0,0,0,0,0,0};
    if (freeze_yaw) rate = 0;
    virtual_yaw += rate/1000.0;
    if (tick%10) return;
    for (int id=0x52;id<=0x53;++id) {
        uint16_t v = (uint16_t)lround(id==0x52 ? rate*32768/2000 : virtual_yaw*32768/180);
        frame[1]=(uint8_t)id;
        frame[6]=(uint8_t)v;
        frame[7]=(uint8_t)(v>>8);
        frame[10]=0;
        for (int j=0;j<10;++j) frame[10]+=frame[j];
        inject(PORT_IMU,frame,sizeof(frame));
    }
}

static unsigned long race_host_ticket, fp_host_ticket, fp_host_hash;

static void host_beats(void)
{
    char beat[64];
    if (tick%150) return;
    if (race_host_ticket) {
        sprintf(beat,"race beat %lu\n",race_host_ticket);
        inject(PORT_DEBUG,beat,strlen(beat));
    }
    if (fp_host_ticket) {
        sprintf(beat,"fp beat %lu %lu\n",fp_host_hash,fp_host_ticket);
        inject(PORT_DEBUG,beat,strlen(beat));
    }
}

static void vehicle_tick(void)
{
    unsigned i;
    static const uint8_t angle[] = {0x55,0x53,0,0,0,0,0,0,0,0,0xa8};
    static const uint8_t gyro[] = {0x55,0x52,0,0,0,0,0,0,0,0,0xa7};
    ++tick;
    host_beats();
    receive_due(PORT_MOTOR);
    receive_due(display_port);
    if (watch_chassis_only && !drift_observer && !lag_ms && stop_feedback==STOP_NORMAL) {
        if (inertial_peer && !(tick%10)) virtual_accel();
        virtual_heading();
    } else if (inertial_peer && !(tick%10)) {
        virtual_accel();
        inject(PORT_IMU,gyro,sizeof(gyro));
        inject(PORT_IMU,angle,sizeof(angle));
    } else if (!(tick % 100)) {
        inject(PORT_IMU, angle, sizeof(angle));
        inject(PORT_IMU, gyro, sizeof(gyro));
    }
    for (i = 1; i <= 4; ++i) {
        /* 一阶滞后，停车帧发出后编码器仍在累加。 */
        if (lag_ms) actual_rpm[i]+=(wheel_rpm[i]-actual_rpm[i])/lag_ms;
        else actual_rpm[i]=wheel_rpm[i];
        encoder[i] += actual_rpm[i] * 65536.0 / 60000.0 *
                      (lateral_error && (i == 1 || i == 4) ? 1.6 : 1.0);
    }
    for (i = 5; i <= 7; ++i) {
        if (!arm_rpm[i]) continue;
        double step = arm_rpm[i] * 65536.0 / 60000.0;
        if (fabs(arm_target[i] - encoder[i]) > fabs(step)) encoder[i] += step;
        else {
            encoder[i] = arm_target[i];
            arm_rpm[i] = 0;
        }
    }
    MotorBus_Poll(tick);
    Attitude_Poll(tick);
    RaceApp_Poll(tick);
    Bench_Poll();
    if (binary_peer) binary_peer();
    else virtual_pi();
    virtual_screen(display_port);
    virtual_motor();
    if (lateral_error && wheel_rpm[1]<0 && wheel_rpm[2]>0 && wheel_rpm[3]<0 && wheel_rpm[4]>0 &&
        -wheel_rpm[1]-wheel_rpm[2]+wheel_rpm[3]+wheel_rpm[4]<0) saw_reverse_trim=true;
    drain(PORT_DEBUG);
    if (check_live_xy && wheel_rpm[1] > 0 && wheel_rpm[2] > 0) {
        const char *report = strstr((char *)bytes,"RACE mode=chassis state=running stage=go_qr ");
        const char *coords = report ? strstr(report," ex=") : NULL;
        int ex, ey, ix, iy;
        if (coords && sscanf(coords," ex=%d ey=%d ix=%d iy=%d",&ex,&ey,&ix,&iy)==4 &&
            ey > 1300 && ey < 2000) {
            if (abs(ex-2125)>15 || abs(ix-2125)>40 || abs(iy-ey)>60) {
                fprintf(stderr,"Unexpected QR coordinates: %s",report);
                assert(false);
            }
            assert(strstr(report,"FIELD mode=chassis state=running ") &&
                   strstr(report," yaw_md=0 imu=1 n=0 p=-"));
            saw_lateral_xy = true;
        }
    }
    if (lag_ms && strstr((char *)bytes,"MOVE done")) {
        const char *line=strstr((char *)bytes,"MOVE done");
        int goal, delta, err;
        assert(sscanf(line,"MOVE done goal=%d delta=%d err=%d",&goal,&delta,&err)==3);
        assert(abs(err)<=12 && goal-delta==err && strstr(line,"auto=1"));
        for (i=1;i<=4;++i) assert(fabs(actual_rpm[i])<0.5);
        if (!stopped_lines) assert(goal==125 && strstr(line,"dir=b"));
        printf("PASS brake %ums lag: goal=%d delta=%d err=%d\n",lag_ms,goal,delta,err);
        ++stopped_lines;
    }
    if (strstr((char *)bytes,"RACE mode=auto state=fault") || strstr((char *)bytes, "RACE mode=auto state=done")) {
        printf("Simulation zone=%u display=%s wait=%u ms: %s", simulated_zone,
               pi_display ? "pi" : display_port == PORT_QR ? "U12-9600" : "U14-115200",
               (unsigned)turntable_wait_ms, bytes);
        fflush(stdout);
    }
}

static void start_race_host(unsigned long hash)
{
    char cmd[80];
    for (unsigned retry=0;retry<20;++retry) {
        command("race status\n","state=armed stage=check");
        if (strstr((char *)bytes,"ready=1")) break;
        for (unsigned ms=0;ms<100;++ms) vehicle_tick();
    }
    command("race status\n","state=armed stage=check ready=1");
    const char *field=strstr((char *)bytes,"ticket=");
    assert(field);
    race_host_ticket=strtoul(field+7,NULL,10);
    sprintf(cmd,"race go %lu %lu\n",hash,race_host_ticket+1);
    command(cmd,"reason=host_not_ready");
    sprintf(cmd,"race go %lu %lu\n",hash,race_host_ticket);
    command(cmd,"");
}

typedef enum { FINISH_EXPECTED, LOST_WHEEL, ROUND_DEADLINE } ExpectedRun;

static void run_vehicle(unsigned long hash, ExpectedRun expected)
{
    unsigned i;
    char cmd[64];
    unsigned first_motion = motor_moves;
    drop_encoder = expected == LOST_WHEEL;
    raw_windows = shown = refresh_count = code_writes = 0;
    sprintf(cmd, "race ready %lu\n", hash);
    command(cmd, "");
    assert(RaceApp_Locked());
    command("manual f 15\n", "ERR RACE locked");
    command("arm 6 zero\n", "ERR RACE locked");
    command("cfg begin\n", "ERR PARAM");
    for (i = 0; i < 400; ++i) vehicle_tick();
    assert(first_motion == motor_moves && !Servo_Busy());
    start_race_host(hash);
    for (i = 0; i < 180100 && RaceApp_Locked(); ++i) vehicle_tick();
    assert(!RaceApp_Locked());
    if (expected != FINISH_EXPECTED) {
        unsigned stopped_at = motor_moves;
        command("race status\n", expected == LOST_WHEEL ? "error=wheel_feedback" : "error=round_timeout");
        if (expected == ROUND_DEADLINE) {
            assert(strstr((char *)bytes, "ms=180000 ") && strstr((char *)bytes, "state=fault"));
            assert(raw_windows == 6 && !strcmp(screen_text[0], "156") && !strcmp(screen_text[4], "231"));
            assert(strstr((char *)bytes, "pick=12 put=11"));
            assert(!strcmp(screen_text[1], "12") && !strcmp(screen_text[6], "11"));
        }
        for (i = 0; i < 500; ++i) vehicle_tick();
        assert(MotorBus_Idle() && motor_moves == stopped_at);
        for (i = 1; i <= 4; ++i) assert(wheel_rpm[i] == 0);
        for (i = 5; i <= 7; ++i) assert(arm_rpm[i] == 0);
        command("pwm off\n", "PWM off");
    } else {
        command("race status\n", "state=done");
        assert(strstr((char *)bytes, "pick=12 put=12"));
        assert(strstr((char *)bytes,"FIELD mode=auto state=done") &&
               strstr((char *)bytes,"n=1 p=4B04B0"));
        assert(strstr((char *)bytes, simulated_zone==1 ?
                      "x=2250 y=2250 posts=1" : "x=2250 y=150 posts=1"));
        assert(strstr((char *)bytes,"FIELD mode=auto state=done ") &&
               strstr((char *)bytes," imu=1 n=1 p="));
        assert(motor_moves-first_motion > 100 && !Servo_Busy());
        if (pi_display) {
            assert(raw_windows == 6 && shown == 26 && !refresh_count && !code_writes);
            return;
        }
        assert(raw_windows == 6 && !shown && refresh_count == 27 && code_writes == 8);
        assert(!strcmp(screen_text[0], "156") && !strcmp(screen_text[2], "123"));
        assert(!strcmp(screen_text[3], "516") && !strcmp(screen_text[4], "231"));
        assert(!strcmp(screen_text[1], "12") && !strcmp(screen_text[6], "12"));
    }
}

static void idle_for(unsigned milliseconds);

static void no_pi_traffic(void)
{
    assert(!drain(PORT_PI));
}

/* 同一场地、同一上限，分别以两种控制方式、三种定位源跑分段及整圈。 */
/* 右移末端注入可观测的前向位移。它模拟里程计能看到的扰动，不模拟轮胎空转。 */
static void compare_offset_recovery(unsigned long hash)
{
    char cmd[80];
    int residual[2] = {0};
    for (unsigned n=0;n<3;++n) {
        bool shifted=false;
        virtual_yaw=37.0;
        prior_x=prior_y=0;
        sprintf(cmd,"race segment %lu 1 3 60 0 1 0 %s 30\n",hash,n ? "pose" : "line");
        command(cmd,"");
        idle_for(1300);
        command("race status\n","state=armed stage=check ready=1");
        unsigned long ticket=strtoul(strstr((char *)bytes,"ticket=")+7,NULL,10);
        sprintf(cmd,"race go %lu %lu\n",hash,ticket);
        command(cmd,"");
        sprintf(cmd,"race beat %lu\n",ticket);
        for (unsigned i=0;i<30000 && RaceApp_Locked();++i) {
            if ((i%200)==100) inject(PORT_DEBUG,cmd,strlen(cmd));
            vehicle_tick();
            MotorNavigation nav=MotorBus_Navigation();
            if (!shifted && nav.mode==NAV_MOVE && nav.lateral && nav.distance_along_mm>1030) {
                int counts=n==2 ? 18000 : 4000;
                for (int w=1;w<=4;++w) encoder[w] += w%2 ? counts : -counts;
                shifted=true;
            }
        }
        assert(shifted && !RaceApp_Locked() && MotorBus_Idle());
        command("race status\n",n==2 ? "error=pose_lost" : "state=done");
        const char *p=strstr((char *)bytes," ex=");
        const char *px=strstr((char *)bytes," px=");
        assert(p && px && atoi(p+4)==atoi(px+4));
        if (n<2) residual[n]=abs(atoi(p+4)-2125);
        else assert(abs(atoi(p+4)-2125)>50);
        for (int w=1;w<=4;++w) assert(!wheel_rpm[w]);
    }
    printf("PASS control offset test X residual line=%d pose=%d mm, excessive offset stopped\n",
           residual[0],residual[1]);
    assert(residual[1]<=4 && residual[0]>residual[1]);
}

static void compare_chassis_control(unsigned long hash)
{
    char cmd[80],setup[50];
    const char *bad[]={"pose 4","pose 201","bad 30","pose 30 extra"};
    for (unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);++i) {
        sprintf(cmd,"race segment %lu 4 5 60 0 1 1 %s\n",hash,bad[i]);
        command(cmd,"ERR RACE");
        assert(!RaceApp_Locked());
    }
    sprintf(cmd,"race chassis %lu pc 60 1 0 pose 30\n",hash);
    command(cmd,"ERR RACE");
    assert(!RaceApp_Locked());
    sprintf(cmd,"race segment %lu 4 5 60 2 1 1 pose 30\n",hash);
    command(cmd,"ERR RACE");
    assert(!RaceApp_Locked());
    for (unsigned full=0;full<2;++full)
    for (unsigned index=0;index<3;++index)
    for (unsigned pose_mode=0;pose_mode<2;++pose_mode) {
        const unsigned sources[]={LOC_ENCODER,LOC_IMU,LOC_KALMAN};
        unsigned source=sources[index];
        unsigned mount=source==LOC_KALMAN ? 0U : 1U;
        inertial_peer=source!=LOC_KALMAN;
        const char *kind = pose_mode ? "pose" : "line";
        unsigned turn = full ? 48U : 20U;
        int peak_turn = 0;
        virtual_yaw=37.0;
        prior_x=prior_y=0;
        if (full) sprintf(cmd,"race chassis %lu pc 60 %u %u %s %u\n",hash,source,mount,kind,turn);
        else sprintf(cmd,"race segment %lu 4 5 60 %u %u 1 %s %u\n",hash,source,mount,kind,turn);
        command(cmd,"");
        idle_for(1300);
        command("race status\n","state=armed stage=check ready=1");
        sprintf(setup,"setup=%s-60-%u-%u-%u",kind,turn,source,mount);
        assert(strstr((char *)bytes,setup));
        unsigned long ticket=strtoul(strstr((char *)bytes,"ticket=")+7,NULL,10);
        sprintf(cmd,"race go %lu %lu\n",hash,ticket);
        command(cmd,"");
        sprintf(cmd,"race beat %lu\n",ticket);
        for (unsigned i=0;i<300000 && RaceApp_Locked();++i) {
            if ((i%200)==100) inject(PORT_DEBUG,cmd,strlen(cmd));
            vehicle_tick();
            int rpm=abs(wheel_rpm[1]+wheel_rpm[2]+wheel_rpm[3]+wheel_rpm[4])/4;
            if (rpm>peak_turn) peak_turn=rpm;
        }
        command("race status\n","mode=chassis state=done stage=finish");
        assert(peak_turn==(int)turn && !RaceApp_Locked() && MotorBus_Idle());
        sprintf(setup,"ctl=%s src=%u px=",kind,source);
        const char *p=strstr((char *)bytes,setup);
        int px,py,gx,gy;
        assert(p && sscanf(p+strlen(setup),"%d py=%d gx=%d gy=%d",&px,&py,&gx,&gy)==4);
        assert(gx==(full ? 2250 : 350) && gy==(full ? 2250 : 1200));
        assert(abs(px-gx)<=25 && abs(py-gy)<=25);
        assert(strstr(p,full ? "aimdeg=0" : "aimdeg=90"));
        printf("PASS control %u %s src=%u turn=%d residual=(%d,%d)\n",full,kind,source,peak_turn,gx-px,gy-py);
    }
}

static void check_offline_chassis(void)
{
    unsigned i, pass;
    unsigned long previous=0, ticket;
    uint32_t screen_tx = Serial_Stats(PORT_SCREEN).tx_bytes;
    uint32_t qr_tx = Serial_Stats(PORT_QR).tx_bytes;
    RaceConfig c;
    char cmd[75];
    RaceConfig_Default(&c);
    c.travel_rpm = 60;
    c.strafe_pct = 110;
    c.pose[RAW_POSE].lift = c.safe_lift;
    wire_delay = watch_chassis_only = true;
    binary_peer = no_pi_traffic;
    for (pass=0;pass<21;++pass) {
        bool saw_process_pose = false;
        if (pass==20) c.arrival_mm = 25;
        virtual_yaw = pass>=16 ? 37 : 0;
        freeze_yaw = pass==19;
        stop_feedback=pass==13 ? STOP_NOISY_RPM : pass==14 ? STOP_CREEP :
                      pass==15 ? STOP_RPM_RECOVERS : STOP_NORMAL;
        reverse_started=first_recheck=started_right=false;
        recheck_speeds=recheck_positions=0;
        lag_ms=pass==4 ? 80U : pass==8 ? 120U : 0U;
        stopped_lines=0;
        check_live_xy=pass==10 || pass==11;
        drift_observer=pass==12;
        saw_lateral_xy=false;
        inertial_peer=pass==5 || pass==6 || pass==9 || check_live_xy || drift_observer || pass>=16;
        prior_x=prior_y=0;
        c.zone = pass==1 ? 2 : 1;
        c.round_ms=pass>=4 ? 1000 : 180000;
        command("cfg begin\n", "state=begin");
        for (i=0;i<race_field_count;++i) {
            sprintf(cmd,"cfg set %s %ld\n",race_fields[i].key,(long)RaceConfig_Get(&c,&race_fields[i]));
            command(cmd,"state=set");
        }
        sprintf(cmd,"cfg bench %lu\n",(unsigned long)RaceConfig_Hash(&c));
        command(cmd,"state=bench");
        sprintf(cmd,"race chassis %lu\n",(unsigned long)RaceConfig_Hash(&c));
        command(cmd,"ERR RACE");
        assert(!RaceApp_Locked());
        if (pass>=4) {
            unsigned long hash=(unsigned long)RaceConfig_Hash(&c);
            sprintf(cmd,"race segment %lu 1 2 60 0 0 0\n",hash);
            command(cmd,"ERR RACE");
            sprintf(cmd,"race segment %lu 1 3 60 1 0 0\n",hash);
            command(cmd,"ERR RACE");
            assert(!RaceApp_Locked());
            sprintf(cmd,"race segment %lu 1 3 60 0 0 1 extra\n",hash);
            command(cmd,"ERR RACE");
            if (pass==20) sprintf(cmd,"race segment %lu 4 5 60 0 1 1\n",hash);
            else if (pass>=16) sprintf(cmd,"race segment %lu 5 6 60 %u 1 0\n",hash,pass==18 ? 3U : (pass-16)%3);
            else if (drift_observer) sprintf(cmd,"race segment %lu 1 3 30 0 1 0\n",hash);
            else if (pass==11) sprintf(cmd,"race chassis %lu pc 1\n",hash);
            else if (pass==10) sprintf(cmd,"race segment %lu 1 3 60 0 1 0\n",hash);
            else if (pass==9) sprintf(cmd,"race segment %lu 1 3 30 3 1 0\n",hash);
            else sprintf(cmd,"race segment %lu %u 3 60 %u %u %u\n",hash,pass==5 ? 2U : 1U,
                    pass==6 ? 3U : pass==5 ? 1U : 0U,inertial_peer ? 1U : 0U,pass==7 ? 1U : 0U);
        } else sprintf(cmd,"race chassis %lu pc\n",(unsigned long)RaceConfig_Hash(&c));
        command(cmd, "");
        sprintf(cmd,"race go %lu %lu\n",(unsigned long)RaceConfig_Hash(&c),previous+1);
        command(cmd,"host_not_ready");
        idle_for(inertial_peer ? 1200 : 400);
        command("race status\n","mode=chassis state=armed stage=check ready=1 pi=0 imu=1 screen=off");
        assert(strstr((char *)bytes,"face=left"));
        if (pass>=4 && pass!=11 && pass<16) assert(strstr((char *)bytes,pass==12 ? "leg=1-3-30-0-1-0" : pass==10 ? "leg=1-3-60-0-1-0" :
                         pass==9 ? "leg=1-3-30-3-1-0" : pass==5 ? "leg=2-3-60-1-1-0" :
                         pass==6 ? "leg=1-3-60-3-1-0" : pass==7 ? "leg=1-3-60-0-0-1" : "leg=1-3-60-0-0-0"));
        assert(strstr((char *)bytes,"ticket="));
        ticket=strtoul(strstr((char *)bytes,"ticket=")+7,NULL,10);
        assert(ticket && ticket!=previous);
        sprintf(cmd,"race go %lu %lu\n",(unsigned long)RaceConfig_Hash(&c),previous);
        command(cmd,"host_not_ready");
        sprintf(cmd,"race go %lu %lu\n",(unsigned long)RaceConfig_Hash(&c)+1,ticket);
        command(cmd,"host_not_ready");
        for (i=1;i<=4;++i) assert(!wheel_rpm[i]);
        idle_for(100);
        idle_for(60);
        idle_for(120);
        sprintf(cmd,"race go %lu %lu\n",(unsigned long)RaceConfig_Hash(&c),ticket);
        command(cmd,"");
        command(cmd,"host_not_ready");
        sprintf(cmd,"race beat %lu\n",ticket);
        previous=ticket;
        if (pass<2 || pass>=4) {
            for (i=0;i<300000 && RaceApp_Locked();++i) {
                if ((i%200)==100) inject(PORT_DEBUG,cmd,strlen(cmd));
                vehicle_tick();
                if (pass==20 && strstr((char *)bytes,"stage=go_store ") &&
                    strstr((char *)bytes," x=1200 y=350 ") && strstr((char *)bytes,"aimdeg=180")) {
                    assert(fabs(virtual_yaw-217.0)<=3.0);
                    saw_process_pose=true;
                }
            }
            if (freeze_yaw) {
                command("race status\n","error=turn_failed");
            } else if (pass>=16) {
                int ex, ey, ix, iy;
                command("race status\n","mode=chassis state=done stage=finish");
                const char *pos=strstr((char *)bytes," ex=");
                if (!pos || sscanf(pos," ex=%d ey=%d ix=%d iy=%d",&ex,&ey,&ix,&iy)!=4) {
                    fprintf(stderr,"missing observed position at pass %u: %s\n",pass,bytes);
                    assert(0);
                }
                assert(abs(ex-350)<=12 && abs(ey-1200)<=12);
                assert(abs(ix-350)<=40 && abs(iy-1200)<=40);
                assert(strstr(pos,"aimdeg=90"));
                assert(fabs(virtual_yaw-(pass==20 ? 127.0 : -53.0))<=1.0);
                if (pass==20) {
                    assert(saw_process_pose);
                    printf("PASS raw -> process -> store, 25 mm tolerance: %s",pos);
                }
            } else if (stop_feedback==STOP_CREEP) {
                command("race status\n","error=wheel_not_stopped");
                assert(!started_right && recheck_positions>=2 && strstr((char *)bytes,"x=2250 y=2250"));
            } else {
                command("race status\n","mode=chassis state=done stage=finish");
                if (pass<2 || pass==11) assert(fabs(virtual_yaw)<=1.0);
                assert(strstr((char *)bytes,pass==0 || pass==11 ? "x=2250 y=2250" : pass==1 ? "x=2250 y=150" :
                              pass==7 ? "x=1200 y=2100" : "x=2125 y=1200"));
                if (stop_feedback==STOP_NOISY_RPM) assert(started_right && recheck_positions>=1);
                if (stop_feedback==STOP_RPM_RECOVERS) assert(started_right && recheck_speeds>=3);
            }
            assert(strstr((char *)bytes,"pick=0 put=0"));
            if (drift_observer) {
                const char *coords=strstr((char *)bytes," ex=");
                int ex, ey, ix, iy;
                assert(coords && sscanf(coords," ex=%d ey=%d ix=%d iy=%d",&ex,&ey,&ix,&iy)==4);
                assert(abs(ex-2125)<=12 && abs(ey-1200)<=12 && abs(ix-ex)>200);
                puts("PASS live coordinates: encoder reaches QR with over 200 mm IMU drift on long strafe");
            }
        } else {
            for (i=0;i<1200 && !wheel_rpm[1];++i) vehicle_tick();
            assert(wheel_rpm[1]);
            if (pass==2) command("stop\n","RACE stopping");
            for (i=0;i<1100;++i) {
                if ((i%200)==100) inject(PORT_DEBUG,"race beat 0\n",12);
                vehicle_tick();
            }
            command("race status\n",pass==2 ? "error=canceled" : "error=host_lost");
            command(cmd,"");
            idle_for(100);
        }
        for (i=1;i<=4;++i) assert(!wheel_rpm[i]);
        if (lag_ms) assert(stopped_lines==2);
        if (check_live_xy) assert(saw_lateral_xy && strstr((char *)bytes," ix="));
        assert(!RaceApp_Locked() && MotorBus_Idle() && !Servo_Busy());
    }
    compare_chassis_control((unsigned long)RaceConfig_Hash(&c));
    compare_offset_recovery((unsigned long)RaceConfig_Hash(&c));
    assert(Serial_Stats(PORT_SCREEN).tx_bytes == screen_tx && Serial_Stats(PORT_QR).tx_bytes == qr_tx);
    lag_ms=0;
    freeze_yaw=false;
    stop_feedback=STOP_NORMAL;
    check_live_xy=false;
    drift_observer=false;
    inertial_peer=false;
    watch_chassis_only = wire_delay = false;
    binary_peer = NULL;
    simulated_zone=1;
    watch_chassis_only=true;
    virtual_yaw=0;
    unsigned long hash=(unsigned long)RaceConfig_Hash(&c);
    sprintf(cmd,"race survey %lu pc 60 3 0 pose 30\n",hash);
    command(cmd,"");
    idle_for(150);
    command("race status\n","error=radar_pwm");
    command("cfg hold 1 1850\n","state=hold");
    ArmTeaching folded[ARM_AXES]={{0}};
    for (i=0;i<ARM_AXES;++i) {
        folded[i].valid=1;
        folded[i].options=6;
        arm_target[5+i]=encoder[5+i]=0;
    }
    folded[2].last=65536;
    assert(MotorBus_References(folded));
    watch_chassis_only=false;
    arm_target[7]=encoder[7]=65536;
    command(cmd,"");
    for(i=0;i<500;++i) { vehicle_tick(); assert(TIM3->CCR1==1850 && !wheel_rpm[1]); }
    command("race status\n","error=not_folded");
    arm_target[7]=encoder[7]=folded[2].last=0;
    assert(MotorBus_References(folded));
    command(cmd,"");
    unsigned before_map=motor_moves;
    for (i=0;i<5100;++i) { vehicle_tick(); assert(motor_moves==before_map && TIM3->CCR1==1850); }
    watch_chassis_only=true;
    command("race status\n","survey=review posts=1");
    assert(strstr((char *)bytes,"ready=0") && strstr((char *)bytes,"p=4B04B0"));
    ticket=strtoul(strstr((char *)bytes,"ticket=")+7,NULL,10);
    sprintf(cmd,"race go %lu %lu\n",hash,ticket);
    command(cmd,"host_not_ready");
    command("race stow 0\n","ERR RACE");
    assert(TIM3->CCR1==1850);
    sprintf(cmd,"race stow %lu\n",ticket);
    command(cmd,"");
    for (i=0;i<800;++i) { vehicle_tick(); assert(motor_moves==before_map); }
    command("race status\n","survey=check");
    assert(strstr((char *)bytes,"ready=1") && TIM3->CCR1==1100);
    sprintf(cmd,"race go %lu %lu\n",hash,ticket);
    command(cmd,"");
    sprintf(cmd,"race beat %lu\n",ticket);
    for (i=0;i<300000 && RaceApp_Locked();++i) {
        if ((i%200)==100) inject(PORT_DEBUG,cmd,strlen(cmd));
        vehicle_tick();
    }
    command("race status\n","mode=chassis state=done stage=finish");
    assert(strstr((char *)bytes,"p=4B04B0") && MotorBus_Idle());
    command("pwm off\n","");
    watch_chassis_only=false;
    assert(MotorBus_References(NULL));
    puts("PASS surveyed circuit: fresh map, stow ticket, pose control, left docking, return");
    puts("PASS offline chassis: both zones, three positioning modes, no round deadline, advance, stop and lost link");
    puts("PASS live coordinates: encoder and IMU while strafing in segment and full-course tests");
    puts("PASS stop recheck: transient speed, -1 RPM with stable position, and encoder creep fault");
    puts("PASS left-side docking: three position modes from process to store and stalled turn");
}

static void check_long_bench_strafe(void)
{
    RaceConfig cfg;
    unsigned i;
    bool saw_large_drift = false;
    int ex, ey, ix, iy;
    const char *line;
    RaceConfig_Default(&cfg);
    cfg.strafe_pct = 110;
    DebugMotion_Apply(&cfg);
    assert(Attitude_Open(115200));
    wire_delay = watch_chassis_only = inertial_peer = drift_observer = true;
    prior_x = prior_y = 0;
    binary_peer = no_pi_traffic;
    idle_for(1000);
    command("nav\n","xy=ready");
    inject(PORT_DEBUG,"locmove r 3000 60 enc 1\n",strlen("locmove r 3000 60 enc 1\n"));
    vehicle_tick();
    assert(!MotorBus_Idle());
    for (i=0; i<24000 && !MotorBus_Idle(); ++i) {
        if (i%100==0) inject(PORT_DEBUG,"keep\nnav\n",9);
        vehicle_tick();
        line=strstr((char *)bytes,"DXY live ");
        if (line && sscanf(line,"DXY live ex=%d ey=%d ix=%d iy=%d",&ex,&ey,&ix,&iy)==4 &&
            ey < -1300 && abs(ix-ex)>200) saw_large_drift=true;
    }
    assert(i>8000 && MotorBus_Idle() && saw_large_drift);
    command("nav\n","DXY last");
    line=strstr((char *)bytes,"DXY last ");
    assert(sscanf(line,"DXY last ex=%d ey=%d ix=%d iy=%d",&ex,&ey,&ix,&iy)==4);
    assert(abs(ex)<12 && abs(ey+3000)<20 && abs(ix-ex)>200);
    assert(!wheel_rpm[1] && !wheel_rpm[2] && !wheel_rpm[3] && !wheel_rpm[4]);
    inertial_peer = drift_observer = wire_delay = watch_chassis_only = false;
    binary_peer = NULL;
    puts("PASS bench coordinates: 3000 mm right strafe completes with large IMU drift");
}

static void check_vehicle_faults(unsigned long hash)
{
    unsigned i, before = motor_moves;
    char cmd[80];
    sprintf(cmd, "race ready %lu\n", hash);
    /* 先看见正确页面内容才允许启动。错误的屏回包不能发出一帧运动控制。 */
    bad_screen = true;
    command(cmd, "");
    for (i=0; i<500 && RaceApp_Locked(); ++i) vehicle_tick();
    bad_screen = false;
    command("race status\n", "error=screen_text");
    assert(!RaceApp_Locked() && before == motor_moves && !Servo_Busy());

    /* 故障黑匣子：验证断电丢失 BKP 后仍可从 Flash Sector 7 恢复，且屏幕显错。 */
    assert(strstr(screen_text[9], "E32") != NULL || strstr(screen_text[2], "E32") != NULL);
    memset(sim_bkp, 0, sizeof(sim_bkp));
    Bench_Init();
    drain(PORT_DEBUG);
    command("fault\n", "FAULT state=saved");
    assert(strstr((char *)bytes, "code=E32") && strstr((char *)bytes, "error=screen_text"));
    assert(RaceApp_FaultLatched());
    command("fault clear\n", "FAULT state=cleared");
    assert(!RaceApp_FaultLatched());
    command("fault\n", "FAULT state=none");
    /* 台架模式复位后重新应用整表。 */
    sprintf(cmd, "cfg begin\n");
    command(cmd, "state=begin");
    {
        RaceConfig tmp;
        RaceConfig_Default(&tmp);
        tmp.zone = 2;
        tmp.screen_port = 2;
        tmp.screen_baud = 9600;
        tmp.travel_rpm = 150;
        for (i = 0; i < 3; ++i) tmp.axis[i].rpm = 200;
        for (i = 0; i < race_field_count; ++i) {
            sprintf(cmd, "cfg set %s %ld\n", race_fields[i].key, (long)RaceConfig_Get(&tmp, &race_fields[i]));
            command(cmd, "state=set");
        }
        sprintf(cmd, "cfg apply %lu\n", (unsigned long)hash);
        command(cmd, "state=applied");
    }
    sprintf(cmd, "race ready %lu\n", hash);

    /* 首次行驶时刻意让斜对角的两轮多走。虽有四路反馈仍要拒绝离开路线。 */
    lateral_error = true;
    saw_reverse_trim = false;
    command(cmd, "");
    for (i=0; i<800; ++i) vehicle_tick();
    start_race_host(hash);
    for (i=0; i<25000 && RaceApp_Locked(); ++i) vehicle_tick();
    lateral_error = false;
    assert(saw_reverse_trim); /* 后退时正 Y 偏移应引起负 Y 修正。 */
    command("race status\n", "error=cross_track");
    for (i=0; i<120; ++i) vehicle_tick();
    assert(!RaceApp_Locked() && before == motor_moves);
    for (i=1; i<=4; ++i) assert(!wheel_rpm[i]);
    command("pwm off\n", "PWM off");

    /* 已开赛时断心跳，不能靠重连继续。 */
    command(cmd, "");
    for (i=0; i<450; ++i) vehicle_tick();
    start_race_host(hash);
    suppress_pong = true;
    for (i=0; i<1600; ++i) vehicle_tick();
    suppress_pong = false;
    command("race status\n", "error=pi_lost");
    assert(!RaceApp_Locked() && before == motor_moves);
    command("pwm off\n", "PWM off");

    /* 树莓派保持在线。只丢失电脑续期也必须让整场中止。 */
    command(cmd, "");
    for (i=0; i<500; ++i) vehicle_tick();
    start_race_host(hash);
    unsigned long lost_ticket = race_host_ticket;
    race_host_ticket = 0;
    for (i=0; i<1300; ++i) vehicle_tick();
    command("race status\n", "error=host_lost");
    assert(!RaceApp_Locked() && MotorBus_Idle() && before == motor_moves);
    char late[80];
    sprintf(late,"race go %lu %lu\n",hash,lost_ticket);
    command(late,"reason=host_not_ready");
    command("pwm off\n","PWM off");

    /* 雷达展开时失联。释放 PWM 不等于雷达收回，下一次测试先恢复安全姿态。 */
    assert(!Servo_RadarClear(1100,350));
    command("cfg hold 1 1100\n","state=hold");
    for (i=0;i<500;++i) vehicle_tick();
    command("pwm off\n","PWM off");

    /* 单件测试。5 号轴刚开始回转时从上位机停止，先停该轴，再停止其他六轴。 */
    sprintf(cmd, "race trial 1 156+123+516+231 %lu\n", hash);
    command(cmd, "");
    for (i=0; i<400; ++i) vehicle_tick();
    start_race_host(hash);
    for (i=0; i<5000 && !arm_rpm[5]; ++i) vehicle_tick();
    assert(arm_rpm[5] && motor_moves == before + 1);
    stopped_axes = 0;
    command("stop\n","RACE stopping");
    for (i=0; i<150; ++i) vehicle_tick();
    assert(!RaceApp_Locked() && MotorBus_Idle() && stopped_axes == 0xfe);
    assert(!arm_rpm[5] && Servo_Busy());
    command("race status\n", "error=canceled");
    assert(strstr((char *)bytes,"pick=0 put=0"));
    command("pwm off\n", "PWM off");
    command(cmd, "");
    for (i=0; i<400; ++i) vehicle_tick();
    start_race_host(hash);
    for (i=0; i<500; ++i) vehicle_tick();
    command("race status\n", "error=need_zero");
    assert(!RaceApp_Locked() && before+1 == motor_moves && !Servo_Busy());
    puts("PASS screen interlock, cross-track, lost Pi, host stop, hold PWM and invalidate reference");
}

static void check_v2_modes(RaceConfig c)
{
    unsigned i;
    char cmd[80];
    uint32_t hash;

    /* 等前一段 取消或 need_zero 的 7 帧停车指令发完再测 cfg hold。 */
    for (i = 0; i < 300; ++i) vehicle_tick();
    assert(MotorBus_Idle());

    /* 1) cfg hold 在示教期持续保持舵机 PWM，同时允许 arm read 并发。 */
    command("cfg hold 1 1850\n", "state=hold port=1 us=1850");
    assert(Servo_Busy() && !Servo_TimedBusy() && TIM3->CCR1 == 1850);
    /* PB4 雷达与 PB5 夹爪共用 TIM3。启用第二路不可覆盖原有雷达脉宽。 */
    command("cfg hold 2 1200\n", "state=hold port=2 us=1200");
    command("cfg hold 3 1500\n", "state=hold port=3 us=1500");
    assert(TIM3->CCR1 == 1850 && TIM3->CCR2 == 1200);
    command("pwm status\n", "claw=1200 radar=1850 tray=1500");
    assert(TIM3->CCER == (TIM_CCER_CC1E | TIM_CCER_CC2E));
    assert(TIM4->CCR1 == 1500 && TIM4->CCER == TIM_CCER_CC1E);
    for (i = 4; i <= 6; ++i) {
        assert(((GPIOB->MODER >> (2U*i)) & 3U) == 2U);
        assert(((GPIOB->AFR[0] >> (4U*i)) & 15U) == 2U);
    }
    assert(((GPIOB->MODER >> 14) & 3U) == 0U); /* PB7 预留 */
    arm_preflight("arm 5 zero\n", 5, 0);
    arm_result("state=zero");
    command("pwm off\n", "PWM off");
    assert(!Servo_Busy());

    assert(!Servo_RadarClear(1100,300));
    command("cfg hold 1 1100\n", "state=hold");
    assert(!Servo_RadarClear(1100,300));
    for (i=0;i<1000;++i) vehicle_tick();
    command("pwm off\n","PWM off");
    assert(Servo_RadarClear(1100,300));

    /* 2) 无视觉单件盲测：无 Pi、无 IMU、无屏幕也可从上位机启动 跑完一次抓放配合。 */
    for (i = 5; i <= 7; ++i) {
        arm_target[i] = encoder[i] = 0;
        sprintf(cmd, "arm %u zero\n", i);
        arm_preflight(cmd, (uint8_t)i, 0);
        arm_result("state=zero");
    }
    hash = RaceConfig_Hash(&c);
    sprintf(cmd, "race blind 1 156+123+516+231 %lu\n", (unsigned long)hash);
    command(cmd, "");
    for (i = 0; i < 400; ++i) vehicle_tick();
    start_race_host(hash);
    for (i = 0; i < 20000 && RaceApp_Locked(); ++i) {
        ++tick;
        host_beats();
        receive_due(PORT_MOTOR);
        for (unsigned a = 5; a <= 7; ++a) {
            if (!arm_rpm[a]) continue;
            double step = arm_rpm[a] * 65536.0 / 60000.0;
            if (fabs(arm_target[a] - encoder[a]) > fabs(step)) encoder[a] += step;
            else { encoder[a] = arm_target[a]; arm_rpm[a] = 0; }
        }
        MotorBus_Poll(tick);
        RaceApp_Poll(tick);
        Bench_Poll();
        virtual_motor();
        drain(PORT_DEBUG);
    }
    assert(!RaceApp_Locked());
    command("race status\n", "RACE mode=blind state=done");

    /* 3) 比赛容错模式：坏屏回包不停车，全程照样跑完 12+12。 */
    command("cfg begin\n", "state=begin");
    c.tolerant_mode = 1;
    command("cfg set tolerant_mode 1\n", "state=set");
    hash = RaceConfig_Hash(&c);
    sprintf(cmd, "cfg apply %lu\n", (unsigned long)hash);
    command(cmd, "state=applied");
    for (i = 5; i <= 7; ++i) {
        arm_target[i] = encoder[i] = 0;
        sprintf(cmd, "arm %u zero\n", i);
        arm_preflight(cmd, (uint8_t)i, 0);
        arm_result("state=zero");
    }
    bad_screen = true;
    raw_windows = shown = refresh_count = code_writes = 0;
    sprintf(cmd, "race ready %lu\n", (unsigned long)hash);
    command(cmd, "");
    for (i = 0; i < 800; ++i) vehicle_tick();
    start_race_host(hash);
    for (i = 0; i < 180000 && RaceApp_Locked(); ++i) vehicle_tick();
    bad_screen = false;
    assert(!RaceApp_Locked());
    command("race status\n", "state=done");
    assert(strstr((char *)bytes, "pick=12 put=12"));
    assert(strstr((char *)bytes, "warn=screen_skip") || strstr((char *)bytes, "tol="));
    puts("PASS v2 modes: cfg hold + arm, blind transfer, tolerant bad-screen 12+12");
}

/* 此时未设置任何三轴参考点，不提供 IMU。校准只允许用 UART5。 */
static void check_observation(unsigned long hash)
{
    char cmd[80];
    unsigned i;
    sprintf(cmd,"sight 22 dst 156+123+516+231 %lu\n",hash);
    command("sight 22\n", "ERR RACE");
    command(cmd, "");
    assert(RaceApp_Locked());
    command("manual l 20\n", "ERR RACE locked");
    for (i=0; i<15200 && RaceApp_Locked(); ++i) {
        RaceApp_Poll(++tick);
        Bench_Poll();
        virtual_pi();
        assert(!drain(PORT_MOTOR) && !drain(PORT_SCREEN) && !drain(PORT_QR) && !Servo_Busy());
        drain(PORT_DEBUG);
    }
    assert(i >= 15000 && !RaceApp_Locked());
    command("race status\n", "RACE mode=look state=done");
    assert(strstr((char*)bytes,"SIGHT action=aim place=stack2 want=5 got=5 slot=2"));
    assert(strstr((char*)bytes,"good=3 need=3 reason=ok"));
    assert(strstr((char*)bytes,"pick=0 put=0"));
    command(cmd,"");
    RaceApp_Poll(++tick);
    virtual_pi();
    command("stop\n","RACE stopping");
    RaceApp_Poll(++tick);
    command("race status\n","error=canceled");
    assert(!RaceApp_Locked() && !drain(PORT_MOTOR) && !Servo_Busy());
    puts("PASS real WATCH-only endpoint, no motor, IMU, PWM or display required");
}

static void check_fold(uint32_t original_hash)
{
    const uint32_t then = tick;
    RaceConfig c;
    ArmTeaching refs[ARM_AXES] = {{0}};
    char start[80], line[80];
    unsigned i, moves_before = motor_moves;
    RaceConfig_Default(&c);
    c.safe_lift = -80;
    c.folded_reach = 60;
    c.folded_rotate = -40;
    command("cfg begin\n", "state=begin");
    command("cfg set safe_lift -80\n", "state=set");
    command("cfg set folded_reach 60\n", "state=set");
    command("cfg set folded_rotate -40\n", "state=set");
    sprintf(line, "cfg bench %lu\n", (unsigned long)RaceConfig_Hash(&c));
    command(line, "state=bench");
    command("fold 0 10\n", "reason=profile");
    sprintf(start, "fold %lu 10\n", (unsigned long)RaceConfig_Hash(&c));
    /* 最后预检的回转轴缺参考点，前两轴也必须保持不动。 */
    refs[ARM_LIFT].valid = refs[ARM_REACH].valid = 1;
    refs[ARM_LIFT].options = refs[ARM_REACH].options = 6;
    assert(MotorBus_References(refs));
    watch_fold_order = true;
    command(start, "state=checking");
    for (i = 0; i < 3000 && ArmFold_Busy(); ++i) {
        if (!(i % 80)) inject(PORT_DEBUG, "keep\n", 5);
        vehicle_tick();
    }
    assert(!ArmFold_Busy() && !fold_move_count);
    assert(strstr((char *)bytes, "FOLD state=fault id=5 reason=unreferenced"));
    refs[ARM_ROTATE].valid = 1;
    refs[ARM_ROTATE].options = 6;
    /* 轴 5 从 2000 脉冲开始，10 RPM 预计约 12 秒，超过原 9 秒的比赛行程预算。 */
    encoder[5] = refs[ARM_ROTATE].last = 40960;
    assert(MotorBus_References(refs));
    command("cfg hold 2 1800\n", "state=hold");
    command(start, "state=checking");
    command("arm 5 clear\n", "ERR FOLD reason=busy");
    for (i = 0; i < 5000 && ArmFold_Busy(); ++i) {
        if (!(i % 80)) inject(PORT_DEBUG, "keep\n", 5);
        vehicle_tick();
    }
    assert(!ArmFold_Busy() && strstr((char *)bytes, "FOLD state=done"));
    assert(fold_move_count == 3 && fold_moves[0] == 6 && fold_moves[1] == 7 && fold_moves[2] == 5);
    assert(fabs(encoder[6] - c.safe_lift * 65536.0 / 3200) < 1.0);
    assert(fabs(encoder[7] - c.folded_reach * 65536.0 / 3200) < 1.0);
    assert(fabs(encoder[5] - c.folded_rotate * 65536.0 / 3200) < 1.0);
    assert(TIM3->CCR2 == 1800 && Servo_Busy());
    command("pwm off\n", "");

    /* 回转越过目标但反馈健康，停车后应能用原参考点再次收车。 */
    for (i = 0; i < ARM_AXES; ++i) refs[i].last = (int32_t)round(encoder[5+i]);
    encoder[5] = refs[ARM_ROTATE].last = 40960;
    assert(MotorBus_References(refs));
    fold_move_count = 0;
    stopped_axes = 0;
    rotate_stop_offset = 600;
    command(start, "state=checking");
    for (i = 0; i < 3000 && ArmFold_Busy(); ++i) {
        if (!(i % 80)) inject(PORT_DEBUG, "keep\n", 5);
        vehicle_tick();
    }
    assert(!ArmFold_Busy() && !rotate_stop_offset && fold_move_count == 1);
    assert(strstr((char *)bytes, "FOLD state=fault id=5 reason=overshoot"));
    for (i = 0; i < 1000 && !MotorBus_Idle(); ++i) vehicle_tick();
    assert(MotorBus_Idle() && (stopped_axes & (1U << 5)));
    fold_move_count = 0;
    command(start, "state=checking");
    for (i = 0; i < 3000 && ArmFold_Busy(); ++i) {
        if (!(i % 80)) inject(PORT_DEBUG, "keep\n", 5);
        vehicle_tick();
    }
    assert(!ArmFold_Busy() && strstr((char *)bytes, "FOLD state=done"));
    assert(fold_move_count == 1 && fold_moves[0] == 5);

    /* 7 轴已确认定位、运动中人工停止。停稳回读后沿用上电参考点。 */
    for (i = 0; i < ARM_AXES; ++i) refs[i].last = (int32_t)round(encoder[5+i]);
    encoder[7] = refs[ARM_REACH].last = 20480;
    assert(MotorBus_References(refs));
    fold_move_count = 0;
    full_timing = true;
    command(start, "state=checking");
    for (i = 0; i < 3000 && encoder[7] > 20300; ++i) {
        if (!(i % 80)) inject(PORT_DEBUG, "keep\n", 5);
        vehicle_tick();
    }
    assert(encoder[7] <= 20300 && arm_rpm[7] && fold_move_count == 1 && fold_moves[0] == 7);
    command("stop\n", "FOLD state=canceled");
    for (i = 0; i < 1000 && !MotorBus_Idle(); ++i) vehicle_tick();
    assert(MotorBus_Idle() && !arm_rpm[7]);
    full_timing = false;
    fold_move_count = 0;
    command(start, "state=checking");
    for (i = 0; i < 3000 && ArmFold_Busy(); ++i) {
        if (!(i % 80)) inject(PORT_DEBUG, "keep\n", 5);
        vehicle_tick();
    }
    assert(!ArmFold_Busy() && strstr((char *)bytes, "FOLD state=done"));
    assert(fold_move_count == 1 && fold_moves[0] == 7);

    for (i = 5; i <= 7; ++i) encoder[i] = 0;
    refs[ARM_ROTATE].last = 0;
    refs[ARM_REACH].last = 0;
    /* 给升降一段长行程，断开续期时第一轴仍在走。 */
    encoder[6] = refs[ARM_LIFT].last = -20480;
    assert(MotorBus_References(refs));
    fold_move_count = 0;
    full_timing = true;
    command(start, "state=checking");
    for (i = 0; i < 3000 && !fold_move_count; ++i) {
        if (!(i % 80)) inject(PORT_DEBUG, "keep\n", 5);
        vehicle_tick();
    }
    assert(fold_move_count == 1 && fold_moves[0] == 6);
    for (i = 0; i < 1000 && ArmFold_Busy(); ++i) vehicle_tick();
    assert(!ArmFold_Busy() && strstr((char *)bytes, "FOLD state=fault id=6 reason=lease"));
    for (i = 0; i < 1000 && !MotorBus_Idle(); ++i) vehicle_tick();
    assert(MotorBus_Idle() && !arm_rpm[6] && fold_move_count == 1);
    full_timing = watch_fold_order = false;
    motor_moves = moves_before;
    for (i = 5; i <= 7; ++i) encoder[i] = arm_target[i] = 0;
    memset(refs, 0, sizeof(refs));
    assert(MotorBus_References(refs));
    command("cfg begin\n", "state=begin");
    command("cfg set safe_lift 0\n", "state=set");
    command("cfg set folded_reach 0\n", "state=set");
    command("cfg set folded_rotate 0\n", "state=set");
    sprintf(line, "cfg apply %lu\n", (unsigned long)original_hash);
    command(line, "state=applied");
    printf("PASS bench fold: profiles, preflight, 6/7/5 arrival, claw hold and link loss (%lu ms)\n",
           (unsigned long)(tick - then));
}

static void check_manual_arm_rejected(const char *line, const char *reason)
{
    unsigned moves_before = motor_moves;
    command(line, "");
    for (unsigned i = 0; i < 1000 && !strstr((char *)bytes, reason); ++i)
        vehicle_tick();
    assert(strstr((char *)bytes, reason));
    assert(MotorBus_Idle() && motor_moves == moves_before);
}

static void check_manual_arm_done(const char *line, unsigned speed)
{
    unsigned before = motor_moves;
    command(line, "");
    for (unsigned i=0; i<5000 && !strstr((char *)bytes,"state=done"); ++i) {
        if (!(i % 80)) inject(PORT_DEBUG,"keep\n",5);
        vehicle_tick();
    }
    assert(strstr((char *)bytes,"state=done") && MotorBus_Idle());
    assert(motor_moves==before+1 && last_arm_speed==speed);
}

static void check_process_drop(uint32_t hash)
{
    ArmTeaching refs[ARM_AXES] = {{0}};
    char cmd[80], beat[40];
    unsigned old_moves=motor_moves;
    RaceConfig defaults, c;
    RaceConfig_Default(&defaults);
    c = defaults;
    c.axis[ARM_ROTATE].max=6400;
    c.axis[ARM_LIFT].min=-12000;
    c.axis[ARM_REACH].max=4400;
    c.tray_depth = 1300;
    c.pose[TRAY_1] = c.pose[TRAY_2] = c.pose[TRAY_3] = (ToolPose){50, -1000, 3662};
    c.pose[PROCESS_2] = (ToolPose){5014, -11300, 1140};
    command("cfg begin\n","state=begin");
    for (unsigned i = 0; i < race_field_count; ++i) {
        const RaceField *field = &race_fields[i];
        int32_t value = RaceConfig_Get(&c, field);
        if (value == RaceConfig_Get(&defaults, field)) continue;
        snprintf(cmd, sizeof(cmd), "cfg set %s %ld\n", field->key, (long)value);
        command(cmd, "state=set");
    }
    sprintf(cmd,"cfg bench %lu\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"state=bench");

    /* 车槽上方可读三轴，但不得直接下探到场地工位的深度。 */
    const int32_t tray_above[ARM_AXES] = {50, 0, 3662};
    for (unsigned i = 0; i < ARM_AXES; ++i) {
        refs[i].valid = 1;
        refs[i].options = 6;
        refs[i].last = (int32_t)lround(tray_above[i] * 65536.0 / 3200.0);
        arm_target[i+5] = encoder[i+5] = refs[i].last;
    }
    assert(MotorBus_References(refs));
    check_manual_arm_rejected("arm 6 target -11300 10\n", "ERR ARM id=6 reason=collision");
    /* 工位尚未收录时，专用单步不改变常规保护。 */
    command("arm 6 teach -129 5\n","reason=args");
    command("arm 6 teach -32 6\n","reason=args");
    command("arm 5 teach -32 5\n","reason=args");
    arm_target[6]=encoder[6]=refs[ARM_LIFT].last=-26624;
    assert(MotorBus_References(refs));
    check_manual_arm_rejected("arm 6 jog -32 5\n","reason=collision");
    check_manual_arm_rejected("arm 6 teach -32 5\n","reason=collision");
    arm_target[5]=encoder[5]=refs[ARM_ROTATE].last=-10240;
    assert(MotorBus_References(refs));
    check_manual_arm_done("arm 6 teach -32 5\n",5);
    check_manual_arm_rejected("arm 6 jog -32 5\n","reason=collision");
    arm_target[6]=encoder[6]=refs[ARM_LIFT].last=-245760;
    assert(MotorBus_References(refs));
    check_manual_arm_rejected("arm 6 teach -32 5\n","reason=range");
    arm_target[5]=encoder[5]=refs[ARM_ROTATE].last=1024;
    arm_target[6]=encoder[6]=refs[ARM_LIFT].last=0;
    assert(MotorBus_References(refs));
    check_manual_arm_done("arm 5 jog +32 30\n",10);
    check_manual_arm_done("arm 5 jog -32 30\n",10);
    arm_target[6] = encoder[6] = refs[ARM_LIFT].last = -20480;
    assert(MotorBus_References(refs));
    check_manual_arm_rejected("arm 5 target 5014 10\n", "ERR ARM id=5 reason=low_lift");
    check_manual_arm_rejected("arm 5 jog +33 20\n", "ERR ARM id=5 reason=low_lift");
    check_manual_arm_done("arm 5 jog +32 20\n",5);
    check_manual_arm_done("arm 6 target -1050 10\n",10);
    assert(fabs(encoder[6]*3200.0/65536.0+1050)<1);
    old_moves = motor_moves;

    for (unsigned i=0;i<ARM_AXES;++i) {
        refs[i].last=0;
        arm_target[i+5]=encoder[i+5]=0;
    }
    assert(MotorBus_References(refs));
    sprintf(cmd,"drop begin %lu 1 2 1 10 50 -11300 3662 5014 -11300 1140\n",
            (unsigned long)RaceConfig_Hash(&c));
    command(cmd, "DROP state=refused reason=arm_collision");
    assert(!ProcessTest_Active() && MotorBus_Idle() && motor_moves == old_moves && !Servo_Busy());
    watch_process_only=process_vision_offset=true;
    sprintf(cmd,"drop begin %lu 1 2 1 90 10 25 50 -1000 3662 5014 -11300 1140\n",
            (unsigned long)RaceConfig_Hash(&c));
    command(cmd,"DROP state=working");
    unsigned long id=strtoul(strstr((char *)bytes,"id=")+3,NULL,10);
    sprintf(beat,"drop beat %lu\n",id);
    for (unsigned step=0;step<=6;++step) {
        const char *expected=step==6 ? "DROP state=done" : "DROP state=ready";
        if (step) {
            if (step==1) {
                rotate_stop_offset = -370; /* 约 18 脉冲不到位，模拟现场停滞。 */
                process_recovery_speed = true;
            }
            if (step==5) rotate_residual_reads = 1;
            sprintf(cmd,"drop step %lu %u\n",id,step);
            command(cmd,"DROP state=working");
        }
        bool done=false;
        for (unsigned i=0;i<8000 && !done;++i) {
            if (!(i%80)) inject(PORT_DEBUG,beat,strlen(beat));
            vehicle_tick();
            done=strstr((char *)bytes,expected)!=NULL;
            if (strstr((char *)bytes,"DROP state=fault")) {
                fprintf(stderr,"Drop step %u: %s",step,bytes);
                break;
            }
        }
        assert(done && MotorBus_Idle());
        if (step==0) {
            assert(motor_moves==old_moves && !Servo_Busy());
            sprintf(cmd,"drop step %lu 2\n",id);
            command(cmd,"reason=sequence");
            command("manual f 60\n","ERR DROP reason=busy");
        }
        if (step==1) {
            assert(!rotate_stop_offset && !process_recovery_speed);
            assert(strstr((char *)bytes,"e5=-13") && fabs(encoder[5]*3200.0/65536.0-5001)<1);
        }
        if (step==2 || step==4 || step==5)
            assert(fabs(encoder[5]*3200.0/65536.0-5034)<1);
        if (step==5) {
            assert(motor_moves-old_moves==6); /* 10 RPM，升降往返各三次 */
            assert(strstr((char *)bytes,"s5=1 s6=0 s7=0"));
        }
        if (step==3) assert(encoder[6]==0 && encoder[7]==0);
        if (step<6) {
            /* No implicit advancement even if subsequent keepalives continue. */
            old_moves=motor_moves;
            for (unsigned j=0;j<280;++j) {
                if (!(j%80)) inject(PORT_DEBUG,beat,strlen(beat));
                vehicle_tick();
            }
            assert(motor_moves==old_moves);
        }
    }
    assert(!ProcessTest_Active() && !process_vision_offset);
    for (unsigned i=1;i<=4;++i) assert(!wheel_rpm[i]);
    for (unsigned i=5;i<=7;++i) {
        /* 多段脉冲换算后允许不足一个脉冲的模拟编码器余量。 */
        assert(fabs(encoder[i])<65536.0/3200);
        arm_target[i]=encoder[i]=0;
    }
    assert(Servo_Busy());
    command("pwm off\n","");
    assert(!Servo_Busy());
    watch_process_only=false;
    const char *modes[]={"fixed","back","store","stack","pick","pick"};
    for (unsigned trial=0;trial<6;++trial) {
        wrong_recheck=trial==5;
        unsigned before_frame=frame_number;
        sprintf(cmd,"drop %s %lu 1 2 1 10 50 -1000 3662 5014 -11300 1140\n",
                modes[trial],(unsigned long)RaceConfig_Hash(&c));
        command(cmd,"DROP state=working");
        id=strtoul(strstr((char *)bytes,"id=")+3,NULL,10);
        sprintf(beat,"drop beat %lu\n",id);
        for (unsigned step=0;step<=(wrong_recheck?3U:6U);++step) {
            unsigned before=motor_moves;
            double lift_before=encoder[6];
            if (step) {
                sprintf(cmd,"drop step %lu %u\n",id,step);
                command(cmd,"DROP state=working");
            }
            const char *expected=wrong_recheck && step==3 ? "reason=vision_timeout" :
                                 step==6 ? "DROP state=done" : "DROP state=ready";
            for (unsigned i=0;i<16000 && !strstr((char *)bytes,expected);++i) {
                if (!(i%80)) inject(PORT_DEBUG,beat,strlen(beat));
                vehicle_tick();
            }
            if (!strstr((char *)bytes,expected)) fprintf(stderr,"%s step=%u %s",modes[trial],step,bytes);
            assert(strstr((char *)bytes,expected));
            if (wrong_recheck && step==3) assert(before==motor_moves && encoder[6]==lift_before && fabs(lift_before)<65536.0/3200);
            for (unsigned i=1;i<=4;++i) assert(!wheel_rpm[i]);
        }
        if (!trial) assert(before_frame==frame_number);
        assert(!ProcessTest_Active());
        command("pwm off\n","");
    }
    wrong_recheck=false;
    /* 错色停在观察位，不会自动收车。下组测试前模拟人工复位。 */
    assert(encoder[5]>100000);
    for (unsigned i=5;i<=7;++i) arm_target[i]=encoder[i]=0;
    assert(MotorBus_References(NULL));
    command("cfg begin\n","state=begin");
    for (unsigned i = 0; i < race_field_count; ++i) {
        const RaceField *field = &race_fields[i];
        int32_t value = RaceConfig_Get(&defaults, field);
        if (value == RaceConfig_Get(&c, field)) continue;
        snprintf(cmd, sizeof(cmd), "cfg set %s %ld\n", field->key, (long)value);
        command(cmd, "state=set");
    }
    sprintf(cmd,"cfg apply %lu\n",(unsigned long)hash);
    command(cmd,"state=applied");
    puts("PASS manual and process drop: unsafe target rejected, staged real poses, correction and long lift");
}

static void check_axis_profiles(void)
{
    RaceConfig c;
    RaceConfig_Default(&c);
    assert(!RaceConfig_Find("drive_x[4]") && !RaceConfig_Find("x_ramp[5]"));
    for (unsigned mask=0;mask<128;mask++) {
        AxisTarget t[7];
        ZdtBatch packed;
        for (unsigned i=0;i<7;i++) {
            c.emm_accel[i]=(mask&(1U<<i)) ? 255 : (int32_t)(i*30);
            t[i]=(AxisTarget){AX_RELATIVE,3200,100,30};
        }
        Axes_Configure(&c);
        for (uint8_t id=1;id<=7;id++) {
            uint32_t opt=(mask&(1U<<(id-1))) ? 4U : 6U;
            assert(Axes_Match(id,opt)==(opt==6U) &&
                   !Axes_Match(id,opt|128U) && !Axes_Match(id,opt^4U));
        }
        for (unsigned speed=0;speed<2;speed++) {
            if (speed) for (unsigned i=0;i<7;i++) t[i]=(AxisTarget){AX_SPEED,30,100,0};
            assert(Axes_Pack(axis_id,t,&packed));
            assert(packed.data[0]==0 && packed.data[1]==0xaa && packed.data[3]==packed.length);
            unsigned included=0,pos=4;
            while (pos<packed.length-1U) {
                const uint8_t *frame=packed.data+pos;
                assert(frame[0]>=1 && frame[0]<=7 && frame[1]==(speed ? 0xf6 : 0xfd));
                unsigned bit=1U<<(frame[0]-1);
                assert(!(included&bit) && frame[5]==c.emm_accel[frame[0]-1]);
                included|=bit;
                assert(frame[3]*256+frame[4]==30);
                if (!speed) assert(frame[8]*256+frame[9]==3200);
                pos+=speed ? 8U : 13U;
            }
            assert(pos+1==packed.length && packed.data[pos]==0x6b && included==127);
        }
    }
    RaceConfig_Default(&c);
    Axes_Configure(&c);
    puts("PASS 128 masks: Emm-only AA, exact distances, per-axis F6/FD acceleration and mode rejection");
}

static void check_automatic(void)
{
    check_axis_profiles();
    unsigned i;
    RaceConfig c;
    char cmd[80];
    uint32_t hash;
    RaceConfig_Default(&c);
    hash = RaceConfig_Hash(&c);
    assert(PiLink_Crc("123456789") == 0x29B1);
    command("race ready 0\n", "ERR RACE");
    command("cfg begin\n", "state=begin");
    command("cfg set zone 0\n", "ERR PARAM");
    command("cfg set zone 2\n", "state=set");
    command("cfg get zone\n", "value=1");
    command("cfg apply 0\n", "reason=hash");
    command("cfg begin\n", "state=begin");
    sprintf(cmd,"cfg apply %lu\n", (unsigned long)hash);
    command(cmd, "state=applied");
    /* 教学中可先把工作区收小。即使默认点超出范围，也必须能启用手动保护。
     * 储存、自动、盲测均拒绝这份未完成的草稿。 */
    c.axis[0].max = 160;
    assert(RaceConfig_Check(&c) && !RaceConfig_CheckBench(&c));
    command("cfg begin\n", "state=begin");
    command("cfg set axis[0].max 160\n", "state=set");
    sprintf(cmd,"cfg apply %lu\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"reason=pose_range");
    sprintf(cmd,"cfg bench %lu\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"state=bench");
    command("cfg info\n","teach=1");
    check_observation(RaceConfig_Hash(&c));
    sprintf(cmd,"cfg save %lu 0 0\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"ERR PARAM");
    sprintf(cmd,"race ready %lu\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"ERR RACE");
    sprintf(cmd,"race blind 1 156+123+516+231 %lu\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"ERR RACE");
    command("cfg pulse 1 3501\n","ERR PARAM");
    command("cfg pulse 4 1500\n","ERR PARAM"); /* PB7 默认不分配角色 */
    command("cfg begin\n", "state=begin");
    command("cfg set axis[0].max 5000\n", "state=set");
    sprintf(cmd,"cfg apply %lu\n",(unsigned long)hash);
    command(cmd,"state=applied");
    RaceConfig_Default(&c);
    command("cfg pulse 1 300\n", "ERR PARAM");
    command("cfg pulse 1 3500\n", "state=pulse port=1 us=3500");
    assert(TIM3->CCR1 == 3500 && TIM3->CCER == TIM_CCER_CC1E && Servo_Busy());
    tick += 1010;
    command("", "");
    assert(!Servo_Busy());

    command("cfg hold 1 1100\n","state=hold");
    for(i=0;i<500;++i) { vehicle_tick(); assert(TIM3->CCR1==1100); }
    command("pwm off\n","PWM off");
    check_fold(hash);
    check_observation(hash);
    check_process_drop(hash);
    command("race dry 156+123+516+231 0\n", "");
    for (i = 0; i < 30000 && RaceApp_Locked(); ++i) {
        RaceApp_Poll(++tick);
        Bench_Poll();
        drain(PORT_DEBUG);
        assert(!drain(PORT_MOTOR) && !drain(PORT_PI) && !drain(PORT_SCREEN) && !Servo_Busy());
    }
    command("race status\n", "state=done");

    command("race go 0 1\n","reason=host_not_ready");
    for (i = 5; i <= 7; ++i) {
        sprintf(cmd,"arm %u zero\n",i);
        arm_preflight(cmd,(uint8_t)i,0);
        arm_result("state=zero");
    }
    wire_delay = full_timing = true;
    run_vehicle(hash, FINISH_EXPECTED);
    run_vehicle(hash, LOST_WHEEL);
    turntable_wait_ms = 3000;
    run_vehicle(hash, ROUND_DEADLINE);

    /* 超时后模拟人工托住机构，三轴回到物理基准再设零。 */
    for (i = 5; i <= 7; ++i) {
        arm_target[i] = encoder[i] = 0;
        sprintf(cmd, "arm %u zero\n", i);
        arm_preflight(cmd, (uint8_t)i, 0);
        arm_result("state=zero");
    }

    /* 只给虚拟车使用的第二组转速。校验每件等 3 秒且反馈正常时能留出余量。 */
    command("cfg begin\n", "state=begin");
    c.travel_rpm = 150;
    command("cfg set travel_rpm 150\n", "state=set");
    for (i=0; i<3; ++i) {
        c.axis[i].rpm = 200;
        sprintf(cmd,"cfg set axis[%u].rpm 200\n", i);
        command(cmd, "state=set");
    }
    hash = RaceConfig_Hash(&c);
    sprintf(cmd,"cfg apply %lu\n", (unsigned long)hash);
    command(cmd, "state=applied");
    run_vehicle(hash, FINISH_EXPECTED);
    /* 另一启停区，备选口 U12，按 9600 波特核查读回期限。 */
    command("cfg begin\n", "state=begin");
    c.zone = simulated_zone = 2;
    display_port = PORT_QR;
    c.screen_port = 2;
    c.screen_baud = 9600;
    command("cfg set zone 2\n", "state=set");
    command("cfg set screen_port 2\n", "state=set");
    command("cfg set screen_baud 9600\n", "state=set");
    hash = RaceConfig_Hash(&c);
    sprintf(cmd,"cfg apply %lu\n", (unsigned long)hash);
    command(cmd,"state=applied");
    run_vehicle(hash, FINISH_EXPECTED);

    pi_display = true;
    c.screen_port = 0;
    command("cfg begin\n", "state=begin");
    command("cfg set screen_port 0\n", "state=set");
    sprintf(cmd,"cfg apply %lu\n", (unsigned long)RaceConfig_Hash(&c));
    command(cmd,"state=applied");
    run_vehicle(RaceConfig_Hash(&c), FINISH_EXPECTED);

    /* 两组不同的 Emm 加速度，末段降速不能提前结束。 */
    for (unsigned test=0;test<2;test++) {
        unsigned before=motor_moves;
        command("cfg begin\n","state=begin");
        c.finish_rpm[0]=8;
        c.emm_accel[4]=test ? 211 : 145;
        command("cfg set finish_rpm[0] 8\n","state=set");
        command(test ? "cfg set emm_accel[4] 211\n" : "cfg set emm_accel[4] 145\n","state=set");
        sprintf(cmd,"cfg apply %lu\n",(unsigned long)RaceConfig_Hash(&c));
        command(cmd,"state=applied");
        virtual_x=0;
        ArmTeaching refs[3]={{0}};
        for (unsigned k=0;k<3;k++) {
            arm_target[5+k]=encoder[5+k]=0;
            refs[k].valid=1; refs[k].options=6;
        }
        assert(MotorBus_References(refs));
        command("arm 5 target 640 30\n","");
        for (unsigned j=0; j<5000 && !strstr((char *)bytes,"state=done");j++) {
            if (!(j%80)) inject(PORT_DEBUG,"keep\n",5);
            vehicle_tick();
        }
        assert(strstr((char *)bytes,"state=done") && strstr((char *)bytes,"rel=640 "));
        assert(motor_moves==before+2 && last_arm_speed==8 && MotorBus_Idle());
        assert(last_arm_accel==(unsigned)c.emm_accel[4]);
    }
    puts("PASS Emm: two-stage 5-axis approach 30 -> 8 RPM, live FD acceleration and fresh final read");
    /* 旧键不再接收。混装和全 X 必须在运动前拒绝，切回 Emm 后复测两轮。 */
    for (unsigned group=0;group<3;group++) {
        command("cfg begin\n","state=begin");
        command("cfg set x_ramp[5] 4000\n","ERR PARAM");
        command("cfg set drive_x[4] 1\n","ERR PARAM");
        command("cfg set emm_accel[4] 256\n","ERR PARAM");
        c.finish_rpm[0]=0;
        c.emm_accel[4]=145;
        c.emm_accel[5]=group==0 ? 193 : group==1 ? 234 : 216;
        command("cfg set finish_rpm[0] 0\n","state=set");
        command("cfg set emm_accel[4] 145\n","state=set");
        sprintf(cmd,"cfg set emm_accel[5] %d\n",(int)c.emm_accel[5]);
        command(cmd,"state=set");
        sprintf(cmd,"cfg apply %lu\n",(unsigned long)RaceConfig_Hash(&c));
        command(cmd,"state=applied");
        if (group<2) {
            virtual_x=group==0 ? 0x55U : 0x7fU;
            check_manual_arm_rejected("arm 7 read\n","reason=mode");
            virtual_x=0;
        }
        ArmTeaching refs[3]={{0}};
        for (unsigned k=0;k<3;k++) {
            arm_target[5+k]=encoder[5+k]=0;
            refs[k].valid=1; refs[k].options=6;
        }
        assert(MotorBus_References(refs));
        if (group<2) {
            run_vehicle(RaceConfig_Hash(&c),FINISH_EXPECTED);
            printf("PASS Emm acceleration %d: full mission 12+12, stopped wheels and arm\n",(int)c.emm_accel[5]);
        }
    }
    pi_display = false;
    c.screen_port = 2;
    command("cfg begin\n", "state=begin");
    command("cfg set screen_port 2\n", "state=set");
    sprintf(cmd,"cfg apply %lu\n", (unsigned long)hash);
    command(cmd,"state=applied");
    check_vehicle_faults(hash);
    check_v2_modes(c);
    /* 本轮末尾屏接在 U12。恢复原来单板测试使用的台架只收模式。 */
    assert(Serial_CanWrite(PORT_QR));
    command("qr 9600\n","QR U12");
    assert(!Serial_CanWrite(PORT_QR));
    wire_delay = false;
    puts("PASS virtual car: real UART IRQs, Pi, IMU, seven Emm axes, 12+12, wheel loss");
}
