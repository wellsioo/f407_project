/* 运行实际的命令、串口 IRQ、控制器、机械轴、上位机命令和 FP 应答，外设使用原台架。 */
#include "fp_app.h"
#include "fp_wire.h"
static FpFrame location, feedback;
static uint16_t peer_sequence;
static void read_fp_vehicle(void)
{
    FpParser parser = {{0},0};
    FpFrame out;
    unsigned i, n = (unsigned)drain(PORT_PI);
    assert(n % 28U == 0);
    for (i=0; i<n; ++i) {
        if (!FpWire_Feed(&parser, bytes[i], &out)) continue;
        assert(out.type == 1 || out.type == 5);
        if (out.type == 1) location = out;
        else feedback = out;
    }
    assert(!parser.used);
}

static void send_fp(unsigned type, unsigned a, unsigned b, unsigned c, unsigned permit)
{
    uint8_t frame[14];
    FpFrame f = {peer_sequence++, (uint16_t)a,(uint16_t)b,(uint16_t)c,(uint8_t)type,(uint8_t)permit};
    FpWire_Encode(&f, frame);
    inject(PORT_PI, frame, sizeof(frame));
}

static void peer_wait(unsigned ms)
{
    unsigned i;
    for (i=0; i<ms; ++i) {
        if (!(i%100)) send_fp(3,0,0,0,0);
        vehicle_tick();
    }
}

static void start_fp_host(unsigned long hash)
{
    char cmd[80];
    command("fp status\n","ready=1");
    const char *field=strstr((char *)bytes,"ticket=");
    assert(field);
    fp_host_ticket=strtoul(field+7,NULL,10);
    fp_host_hash=hash;
    sprintf(cmd,"fp go %lu %lu\n",hash,fp_host_ticket+1);
    command(cmd,"reason=host_not_ready");
    sprintf(cmd,"fp go %lu %lu\n",hash,fp_host_ticket);
    command(cmd,"");
}

static void check_fp_vehicle(void)
{
    RaceConfig cfg;
    char cmd[80];
    unsigned i, start_moves=motor_moves, initial;
    unsigned long hash;
    bool reached=false, drove=false;
    MockFlash_Reset();
    wire_delay = full_timing = true;
    display_port = PORT_SCREEN;
    boot_as(false);
    RaceConfig_Default(&cfg);
    cfg.travel_rpm=100;
    for (i=0;i<3;++i) cfg.axis[i].rpm=200;
    hash=(unsigned long)RaceConfig_Hash(&cfg);
    assert(!Profile_Save(&cfg,8191,BOOT_MATCH));
    boot_as(false);
    drain(PORT_PI);
    binary_peer=read_fp_vehicle;
    command("fp listen\n","");
    vehicle_tick();
    assert(FpApp_Busy() && location.type==1 && !location.flags && feedback.type==5 && !feedback.flags);
    command("nav\n","NAV ");
    command("fp status\n","uart_rx=0");
    inject(PORT_PI,"abc",3);
    for (i=0;i<260;++i) vehicle_tick();
    command("fp status\n","uart_rx=3");
    command("manual f 10\n","ERR FP reason=busy");
    send_fp(3,700,600,0,1);
    vehicle_tick();
    send_fp(4,2,1,257,1);
    for (i=0;i<400;++i) vehicle_tick();
    assert(!feedback.flags && !feedback.a && !location.flags && !Servo_Busy() && MotorBus_Idle());
    assert(motor_moves==start_moves);
    command("fp stop\n","");
    vehicle_tick();
    assert(!FpApp_Busy());
    command("fp ready 2250 150 0 0\n","ERR FP reason=args");
    sprintf(cmd,"cfg datum %lu\n",hash);
    command(cmd,"state=checking");
    idle_for(800);
    assert(!FixedStart_Busy() && !FixedStart_Failed());
    sprintf(cmd,"fp ready 500 600 0 %lu\n",hash);
    command(cmd,"");
    vehicle_tick();
    /* 设备持续重放同一停帧不能让过期的准备许可保持有效。 */
    peer_wait(100);
    for (i=0;i<3;++i) { --peer_sequence; peer_wait(100); }
    command("fp status\n","ready=0");
    peer_wait(390);
    assert(!location.flags && !feedback.flags && !Servo_Busy());
    start_fp_host(hash);
    peer_wait(1400);
    if (feedback.flags!=3) { command("fp status\n","FP "); fprintf(stderr,"%s",bytes); }
    assert(feedback.flags==3 && location.flags==1 && location.a==500 && location.b==600);
    initial=tick;
    for (i=0;i<6500;++i) {
        if (!(i%100)) {
            if (location.a>=688) reached=true;
            if (!reached) send_fp(3,700,600,0,1);
            else send_fp(3,0,0,0,0);
        }
        vehicle_tick();
        if (wheel_rpm[1]) drove=true;
        if (!FpApp_Busy() || (reached && !(feedback.flags&8) && MotorBus_Idle())) break;
    }
    if (!reached || feedback.flags!=3) { command("fp status\n","FP "); fprintf(stderr,"%s",bytes); }
    assert(drove && reached && feedback.flags==3 && location.a>=688 && location.a<=712);
    printf("PASS FP3 real bus, virtual encoders: x=%u y=%u in %lu ms\n",
           location.a,location.b,(unsigned long)(tick-initial));
    peer_wait(550);
    for (i=0;i<30000;++i) {
        if (!(i%100)) send_fp(4,2,1,257,1);
        vehicle_tick();
        if (!FpApp_Busy() || (feedback.a==2 && feedback.b==2)) break;
    }
    if (feedback.b!=2) { command("fp status\n","FP "); fprintf(stderr,"%s",bytes); }
    assert(feedback.flags==3 && feedback.a==2 && feedback.b==2 && motor_moves>start_moves);
    initial=motor_moves;
    send_fp(4,2,1,257,1);
    for(i=0;i<80;++i) vehicle_tick();
    assert(motor_moves==initial);
    peer_wait(300);
    command("fp finish\n","reason=not_finished");
    for(i=0;i<400;++i) vehicle_tick();
    assert(!FpApp_Busy() && (feedback.flags&4) && !location.flags);
    command("fp status\n","error=fp_lost");
    command("pwm off\n","PWM off");
    fp_host_ticket=0;
    binary_peer=NULL;
    wire_delay=false;
    puts("PASS FP monitor no motion, host start, initial pose, actual arm driver, step replay and dropout");
}

static void check_fp_drive_only(void)
{
    RaceConfig cfg;
    char cmd[80];
    unsigned i, arm_moves = motor_moves;
    int peak = 0;
    unsigned long hash;
    MockFlash_Reset();
    wire_delay = full_timing = true;
    RaceConfig_Default(&cfg);
    cfg.travel_rpm = 100;
    assert(!Profile_Save(&cfg,8191,BOOT_MATCH));
    boot_as(false);
    drain(PORT_PI);
    binary_peer=read_fp_vehicle;
    hash=(unsigned long)RaceConfig_Hash(&cfg);
    sprintf(cmd,"fp drivecheck 500 600 0 %lu 4\n",hash);
    command(cmd,"reason=fp_test_rpm");
    sprintf(cmd,"fp drivecheck 500 600 0 %lu 201\n",hash);
    command(cmd,"reason=fp_test_rpm");
    assert(!FpApp_Busy());
    /* 雷达已经在安全位置保持时可准备，取消时应保留当前输出。 */
    Servo_Configure(PWM_CN2,1000,2000);
    assert(Servo_Hold(PWM_CN2,1500));
    sprintf(cmd,"fp drivecheck 500 600 0 %lu 5\n",hash);
    command(cmd,"");
    peer_wait(200);
    command("fp status\n","test_rpm=5");
    command("fp stop\n","");
    vehicle_tick();
    assert(!FpApp_Busy() && Servo_Busy());
    command("pwm off\n","PWM off");
    sprintf(cmd,"fp drivecheck 500 600 0 %lu 200\n",hash);
    command(cmd,"");
    peer_wait(300);
    assert(FpApp_Busy() && feedback.flags==16 && !location.flags);
    start_fp_host(hash);
    peer_wait(1100);
    assert(feedback.flags==19 && location.flags==1);
    assert(!Servo_Busy() && motor_moves==arm_moves);
    for (i=0;i<1900;++i) {
        if (!(i%100)) send_fp(3,2000,600,0,1);
        vehicle_tick();
        if (wheel_rpm[1]>peak) peak=wheel_rpm[1];
        assert(wheel_rpm[1]<=200 && wheel_rpm[1]>=-200);
    }
    assert(peak>180 && FpApp_Busy() && location.a>500 && !Servo_Busy());
    command("fp status\n","test_rpm=200");
    send_fp(4,2,1,257,1);
    for(i=0;i<450;++i) vehicle_tick();
    assert(!FpApp_Busy() && (feedback.flags&4) && !location.flags && !Servo_Busy());
    assert(motor_moves==arm_moves);
    command("fp status\n","error=fp_test_arm");
    command(cmd,"");
    peer_wait(350);
    start_fp_host(hash);
    peer_wait(500);
    assert(FpApp_Busy() && location.flags==1);
    fp_host_ticket=0;
    peer_wait(1100);
    assert(!FpApp_Busy() && !location.flags && MotorBus_Idle());
    command("fp status\n","error=host_lost");
    binary_peer=NULL;
    wire_delay=false;
    puts("PASS independent FP drive check: host start, 5–200 RPM, radar hold, no arm, reject FP4");
}
