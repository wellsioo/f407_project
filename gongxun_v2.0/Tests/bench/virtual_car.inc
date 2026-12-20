/* 使用 test_bench.c 的虚拟寄存器和 IRQ 工具。控制器及任务流程全部运行
 * 正式代码。只在串口的另一端代替电机、姿态模块和 Pi，不打开真实 COM 口。 */
#include "race_app.h"
#include "pi_link.h"
#include <math.h>

static int wheel_rpm[5];
static double encoder[8], arm_target[8];
static int arm_rpm[8];
static char queued_reply[256];
static uint32_t reply_at;
static unsigned long pending_ticket;
static bool full_timing;
static unsigned motor_moves, shown, frame_number;
static bool drop_encoder, suppress_pong, lateral_error;
static unsigned stopped_axes;
static unsigned simulated_zone = 1;
static Port display_port = PORT_SCREEN;
static bool pi_display;
static uint32_t turntable_wait_ms;
static unsigned raw_windows;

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
        break;
    case 0x42:
        memcpy(reply, emm_config, sizeof(emm_config));
        reply[0] = reply[20] = (uint8_t)id;
        n = 33;
        break;
    case 0x35:
        n = 6;
        if (id <= 4) {
            reply[2] = wheel_rpm[id] < 0;
            reply[4] = (uint8_t)abs(wheel_rpm[id]);
        } else {
            reply[2] = arm_rpm[id] < 0;
            reply[3] = (uint8_t)(abs(arm_rpm[id]) >> 8);
            reply[4] = (uint8_t)abs(arm_rpm[id]);
        }
        break;
    case 0x36:
        if (drop_encoder && id == 3 && wheel_rpm[id]) return;
        pos = (int32_t)round(encoder[id]);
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
static void vehicle_tick(void)
{
    unsigned i;
    static const uint8_t angle[] = {0x55,0x53,0,0,0,0,0,0,0,0,0xa8};
    static const uint8_t gyro[] = {0x55,0x52,0,0,0,0,0,0,0,0,0xa7};
    ++tick;
    receive_due(PORT_MOTOR);
    receive_due(display_port);
    if (!(tick % 100)) {
        inject(PORT_IMU, angle, sizeof(angle));
        inject(PORT_IMU, gyro, sizeof(gyro));
    }
    for (i = 1; i <= 4; ++i)
        encoder[i] += wheel_rpm[i] * 65536.0 / 60000.0 *
                      (lateral_error && (i == 1 || i == 4) ? 1.6 : 1.0);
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
    drain(PORT_DEBUG);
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
    command(cmd, "");
    for (i=0; i<800; ++i) vehicle_tick();
    keys = 1;
    for (i=0; i<50; ++i) vehicle_tick();
    keys = 0;
    for (i=0; i<25000 && RaceApp_Locked(); ++i) vehicle_tick();
    lateral_error = false;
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
    command("cfg hold 1 1200\n", "state=hold port=1 us=1200");
    assert(Servo_Busy() && !Servo_TimedBusy() && TIM3->CCR1 == 1200);
    /* PB4 夹爪与 PB5 雷达共用 TIM3。启用第二路不可覆盖原有夹爪脉宽。 */
    command("cfg hold 2 1850\n", "state=hold port=2 us=1850");
    command("cfg hold 3 1500\n", "state=hold port=3 us=1500");
    assert(TIM3->CCR1 == 1200 && TIM3->CCR2 == 1850);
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
    command("cfg pulse 1 2200\n","ERR PARAM");
    command("cfg pulse 4 1500\n","ERR PARAM"); /* PB7 默认不分配角色 */
    command("cfg begin\n", "state=begin");
    command("cfg set axis[0].max 5000\n", "state=set");
    sprintf(cmd,"cfg apply %lu\n",(unsigned long)hash);
    command(cmd,"state=applied");
    RaceConfig_Default(&c);
    command("cfg pulse 1 300\n", "ERR PARAM");
    command("cfg pulse 1 1500\n", "state=pulse port=1 us=1500");
    assert(TIM3->CCR1 == 1500 && TIM3->CCER == TIM_CCER_CC1E && Servo_Busy());
    tick += 1010;
    command("", "");
    assert(!Servo_Busy());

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
