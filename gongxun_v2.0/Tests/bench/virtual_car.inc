/* 使用 test_bench.c 的虚拟寄存器和 IRQ 工具。控制器及任务流程全部运行
 * 正式代码。只在串口的另一端代替电机、姿态模块和 Pi，不打开真实 COM 口。 */
#include "race_app.h"
#include "key_check.h"
#include "arm_fold.h"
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
static unsigned motor_moves, shown, frame_number;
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
static bool watch_chassis_only;

static void virtual_motor(void)
{
    size_t n = drain(PORT_MOTOR);
    size_t sent_length = n;
    uint8_t reply[33] = {0};
    unsigned i, id;
    int32_t pos;
    uint32_t value;
    if (!n) return;
    id = bytes[0];
    if (watch_chassis_only) assert(id <= 4);
    if (id == 0) {
        assert(bytes[1] == 0xAA && (n == 25 || n == 37));
        for (i = 1; i <= 4; ++i) {
            uint8_t *p = bytes + 4 + (i-1)*(n == 25 ? 5 : 8);
            assert(p[0] == i);
            if (p[1] == 0xFE) wheel_rpm[i] = 0;
            else {
                assert(p[1] == 0xF6);
                wheel_rpm[i] = (p[2] ? -1 : 1) * (p[3]*256 + p[4]);
            }
        }
        if (stop_feedback != STOP_NORMAL) {
            if (wheel_rpm[1]<0 && wheel_rpm[2]>0) reverse_started=true;
            if (wheel_rpm[1]>0 && wheel_rpm[2]>0) started_right=true;
        }
        return;
    }
    assert(id <= 7);
    reply[0] = (uint8_t)id;
    reply[1] = bytes[1];
    switch (bytes[1]) {
    case 0x16: n = 7; break;
    case 0x1A: n = 4; reply[2] = 6; break;
    case 0x3C:
        n = 5;
        reply[2] = 3;
        reply[3] = (id >= 5 && arm_rpm[id]) ? 1 : 3;
        if (id==1 && reverse_started && !started_right && !wheel_rpm[1]) first_recheck=true;
        break;
    case 0x42:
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
            reply[2] = arm_rpm[id] < 0;
            reply[3] = (uint8_t)(abs(arm_rpm[id]) >> 8);
            reply[4] = (uint8_t)abs(arm_rpm[id]);
        }
        break;
    case 0x36:
        if (drop_encoder && id == 3 && wheel_rpm[id]) return;
        pos = (int32_t)round(encoder[id]);
        if (id==1 && first_recheck && !started_right && stop_feedback!=STOP_NORMAL) {
            ++recheck_positions;
            if (stop_feedback==STOP_CREEP) pos -= 110*(int32_t)recheck_positions;
        }
        value = (uint32_t)labs(pos);
        reply[2] = pos < 0;
        for (i = 0; i < 4; ++i) reply[6-i] = (uint8_t)(value >> (8*i));
        n = 8;
        break;
    case 0xFD:
        /* 以指令速度积分位置。这里不模拟负载、摩擦或加速曲线。 */
        assert(id >= 5 && bytes[10] == 2 && !bytes[11]);
        pos = 0;
        for (i = 6; i < 10; ++i) pos = pos*256 + bytes[i];
        assert(!arm_rpm[id] && pos > 0);
        if (watch_fold_order) {
            assert(fold_move_count < sizeof(fold_moves)/sizeof(fold_moves[0]));
            fold_moves[fold_move_count++] = id;
        }
        arm_target[id] = encoder[id] + (bytes[2] ? -pos : pos) * 65536.0 / 3200;
        if (full_timing) arm_rpm[id] = (bytes[2] ? -1 : 1) * (bytes[3]*256 + bytes[4]);
        else encoder[id] = arm_target[id];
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
            sprintf(out, "R %lu OBS %u 20 99 %u %u 0 0 %d", ticket, ++frame_number,
                    color, slot, !full_timing || (tick >= raw_ready && ++still >= 3));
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

static void vehicle_tick(void)
{
    unsigned i;
    static const uint8_t angle[] = {0x55,0x53,0,0,0,0,0,0,0,0,0xa8};
    static const uint8_t gyro[] = {0x55,0x52,0,0,0,0,0,0,0,0,0xa7};
    ++tick;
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

typedef enum { FINISH_EXPECTED, LOST_WHEEL, ROUND_DEADLINE } ExpectedRun;

static void run_vehicle(unsigned long hash, ExpectedRun expected)
{
    unsigned i;
    char cmd[64];
    unsigned first_motion = motor_moves;
    drop_encoder = expected == LOST_WHEEL;
    raw_windows = shown = refresh_count = code_writes = 0;
    sprintf(cmd, "race ready %lu\n", hash);
    keys = 1;
    command(cmd, "");
    assert(RaceApp_Locked());
    command("manual f 15\n", "ERR RACE locked");
    command("arm 6 zero\n", "ERR RACE locked");
    command("cfg begin\n", "ERR PARAM");
    for (i = 0; i < 400; ++i) vehicle_tick();
    assert(first_motion == motor_moves && !Servo_Busy());
    keys = 0;
    for (i = 0; i < 100; ++i) vehicle_tick();
    keys = 1;
    for (i = 0; i < 60; ++i) vehicle_tick();
    keys = 0;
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
        assert(strstr((char *)bytes, simulated_zone==1 ?
                      "x=2250 y=2250 posts=1" : "x=2250 y=150 posts=1"));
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

static void idle_for(unsigned milliseconds, uint8_t press);

static void check_start_key(void)
{
    command("cfg key 0\n", "KEY state=idle");
    idle_for(260, 0);
    idle_for(130, 1);
    idle_for(120, 0);
    command("cfg info\n", "keyok=0");
}

static void no_pi_traffic(void)
{
    assert(!drain(PORT_PI));
}

static void check_offline_chassis(void)
{
    unsigned i, pass;
    unsigned long previous=0, ticket;
    int verified=KeyCheck_Verified();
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
    KeyCheck_Init(-1);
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
            else if (pass>=16) sprintf(cmd,"race segment %lu 5 6 60 %u 1 0\n",hash,(pass-16)%3);
            else if (drift_observer) sprintf(cmd,"race segment %lu 1 3 30 0 1 0\n",hash);
            else if (pass==11) sprintf(cmd,"race chassis %lu pc 1\n",hash);
            else if (pass==10) sprintf(cmd,"race segment %lu 1 3 60 0 1 0\n",hash);
            else if (pass==9) sprintf(cmd,"race segment %lu 1 3 30 2 1 0\n",hash);
            else sprintf(cmd,"race segment %lu %u 3 60 %u %u %u\n",hash,pass==5 ? 2U : 1U,
                    inertial_peer ? pass-4 : 0U,inertial_peer ? 1U : 0U,pass==7 ? 1U : 0U);
        } else sprintf(cmd,"race chassis %lu pc\n",(unsigned long)RaceConfig_Hash(&c));
        keys=1;
        command(cmd, "");
        sprintf(cmd,"race go %lu %lu\n",(unsigned long)RaceConfig_Hash(&c),previous+1);
        command(cmd,"chassis_not_ready");
        idle_for(inertial_peer ? 1200 : 400,1);
        command("race status\n","mode=chassis state=armed stage=check ready=1 pi=0 imu=1 screen=off");
        assert(strstr((char *)bytes,"face=left"));
        if (pass>=4 && pass!=11 && pass<16) assert(strstr((char *)bytes,pass==12 ? "leg=1-3-30-0-1-0" : pass==10 ? "leg=1-3-60-0-1-0" :
                         pass==9 ? "leg=1-3-30-2-1-0" : pass==5 ? "leg=2-3-60-1-1-0" :
                         pass==6 ? "leg=1-3-60-2-1-0" : pass==7 ? "leg=1-3-60-0-0-1" : "leg=1-3-60-0-0-0"));
        assert(strstr((char *)bytes,"ticket="));
        ticket=strtoul(strstr((char *)bytes,"ticket=")+7,NULL,10);
        assert(ticket && ticket!=previous);
        sprintf(cmd,"race go %lu %lu\n",(unsigned long)RaceConfig_Hash(&c),previous);
        command(cmd,"chassis_not_ready");
        sprintf(cmd,"race go %lu %lu\n",(unsigned long)RaceConfig_Hash(&c)+1,ticket);
        command(cmd,"chassis_not_ready");
        for (i=1;i<=4;++i) assert(!wheel_rpm[i]);
        idle_for(100,0);
        idle_for(60,1);
        idle_for(120,0);
        keys=pass==1;
        sprintf(cmd,"race go %lu %lu\n",(unsigned long)RaceConfig_Hash(&c),ticket);
        command(cmd,"");
        command(cmd,"chassis_not_ready");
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
                assert(pos && sscanf(pos," ex=%d ey=%d ix=%d iy=%d",&ex,&ey,&ix,&iy)==4);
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
            idle_for(100,0);
        }
        for (i=1;i<=4;++i) assert(!wheel_rpm[i]);
        if (lag_ms) assert(stopped_lines==2);
        if (check_live_xy) assert(saw_lateral_xy && strstr((char *)bytes," ix="));
        assert(!RaceApp_Locked() && MotorBus_Idle() && !Servo_Busy());
    }
    assert(Serial_Stats(PORT_SCREEN).tx_bytes == screen_tx && Serial_Stats(PORT_QR).tx_bytes == qr_tx);
    lag_ms=0;
    freeze_yaw=false;
    stop_feedback=STOP_NORMAL;
    check_live_xy=false;
    drift_observer=false;
    inertial_peer=false;
    watch_chassis_only = wire_delay = false;
    binary_peer = NULL;
    KeyCheck_Init(verified);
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
    idle_for(1000,0);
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
    /* 台架模式复位后重新核验按键，再应用整表。 */
    check_start_key();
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
    keys = 1;
    for (i=0; i<50; ++i) vehicle_tick();
    keys = 0;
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
    keys = 1;
    for (i=0; i<50; ++i) vehicle_tick();
    keys = 0;
    suppress_pong = true;
    for (i=0; i<1600; ++i) vehicle_tick();
    suppress_pong = false;
    command("race status\n", "error=pi_lost");
    assert(!RaceApp_Locked() && before == motor_moves);
    command("pwm off\n", "PWM off");

    /* 单件测试。5 号轴刚开始回转时按 KEY，先停该轴，再停止其他六轴。 */
    sprintf(cmd, "race trial 1 156+123+516+231 %lu\n", hash);
    command(cmd, "");
    for (i=0; i<400; ++i) vehicle_tick();
    keys = 1;
    for (i=0; i<50; ++i) vehicle_tick();
    keys = 0;
    for (i=0; i<5000 && !arm_rpm[5]; ++i) vehicle_tick();
    assert(arm_rpm[5] && motor_moves == before + 1);
    stopped_axes = 0;
    keys = 1;
    vehicle_tick();
    keys = 0;
    for (i=0; i<150; ++i) vehicle_tick();
    assert(!RaceApp_Locked() && MotorBus_Idle() && stopped_axes == 0xfe);
    assert(!arm_rpm[5] && Servo_Busy());
    command("race status\n", "error=canceled");
    assert(strstr((char *)bytes,"pick=0 put=0"));
    command("pwm off\n", "PWM off");
    command(cmd, "");
    for (i=0; i<400; ++i) vehicle_tick();
    keys = 1;
    for (i=0; i<50; ++i) vehicle_tick();
    keys = 0;
    for (i=0; i<500; ++i) vehicle_tick();
    command("race status\n", "error=need_zero");
    assert(!RaceApp_Locked() && before+1 == motor_moves && !Servo_Busy());
    puts("PASS screen interlock, cross-track, lost Pi, KEY, hold PWM and invalidate reference");
}

static void check_v2_modes(RaceConfig c)
{
    unsigned i;
    char cmd[80];
    uint32_t hash;

    /* 等前一段 KEY/need_zero 的 7 帧停车指令发完再测 cfg hold。 */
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

    /* 2) 无视觉单件盲测：无 Pi、无 IMU、无屏幕也可按 KEY 跑完一次抓放配合。 */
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
    keys = 1;
    for (i = 0; i < 50; ++i) vehicle_tick();
    keys = 0;
    for (i = 0; i < 20000 && RaceApp_Locked(); ++i) {
        ++tick;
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
    keys = 1;
    for (i = 0; i < 50; ++i) vehicle_tick();
    keys = 0;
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

    for (i = 5; i <= 7; ++i) encoder[i] = 0;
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

static void check_automatic(void)
{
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

    check_fold(hash);
    check_observation(hash);
    command("race dry 156+123+516+231 0\n", "");
    for (i = 0; i < 30000 && RaceApp_Locked(); ++i) {
        RaceApp_Poll(++tick);
        Bench_Poll();
        drain(PORT_DEBUG);
        assert(!drain(PORT_MOTOR) && !drain(PORT_PI) && !drain(PORT_SCREEN) && !Servo_Busy());
    }
    command("race status\n", "state=done");

    sprintf(cmd,"race ready %lu\n",(unsigned long)hash);
    command(cmd, "reason=key_unverified");
    sprintf(cmd,"race trial 4 156+123+516+231 %lu\n",(unsigned long)hash);
    command(cmd, "reason=key_unverified");
    sprintf(cmd,"race blind 4 156+123+516+231 %lu\n",(unsigned long)hash);
    command(cmd, "reason=key_unverified");
    check_start_key();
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
