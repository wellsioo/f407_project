/* 不开串口。用真实上位机启动状态机、寄存器模拟器和 Flash 字数组跑冷启动。 */
#include "mock_flash.h"
#include "profile_store.h"
#include "debug_race.h"
#include "fixed_start.h"

static void boot_as(bool power)
{
    cold_boot = power;
    assert(MotorBus_Idle() && !RaceApp_Locked() && !FixedStart_Busy());
    assert(MotorBus_References(NULL));
    DebugRace_Init();
    DebugRace_Boot(tick);
    drain(PORT_DEBUG);
}

static void idle_for(unsigned milliseconds)
{
    unsigned before = motor_moves, i;
    while (milliseconds--) {
        vehicle_tick();
        assert(before == motor_moves && !Servo_Busy());
        for (i = 1; i <= 4; ++i) assert(!wheel_rpm[i]);
    }
}

static void check_teach_boot(void)
{
    static const int32_t positions[ARM_AXES] = {71025, -11234, 634};
    RaceConfig c;
    MotorOutcome out;
    unsigned long hash;
    unsigned i;
    char line[80];

    MockFlash_Reset();
    boot_as(true);
    RaceConfig_Default(&c);
    c.axis[ARM_ROTATE].min = -464; /* 实测限位内仍留着尚未示教的默认任务点。 */
    assert(!RaceConfig_CheckBench(&c) && !strcmp(RaceConfig_Check(&c), "pose_range"));
    hash = (unsigned long)RaceConfig_Hash(&c);
    command("cfg begin\n", "state=begin");
    command("cfg set axis[0].min -464\n", "state=set");
    sprintf(line, "cfg bench %lu\n", hash);
    command(line, "state=bench");
    sprintf(line, "cfg save %lu 0 3\n", hash);
    command(line, "reason=profile_unmeasured");
    sprintf(line, "cfg save %lu 4 3\n", hash);
    command(line, "boot=3");
    for (i = 0; i < ARM_AXES; ++i) encoder[5+i] = positions[i];
    boot_as(false);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    boot_as(true);
    assert(FixedStart_Busy());
    idle_for(2500);
    assert(!FixedStart_Busy() && !RaceApp_Locked() && !strcmp(FixedStart_Last(), "ready"));
    command("cfg info\n", "teach=1");
    command("cfg get axis[0].min\n", "value=-464");
    sprintf(line, "race ready %lu\n", hash);
    command(line, "ERR RACE");
    sprintf(line, "cfg save %lu 8191 2\n", hash);
    command(line, "ERR PARAM");
    for (i = 0; i < ARM_AXES; ++i) {
        sprintf(line, "arm %u read\n", 5+i);
        command(line, "");
        idle_for(500);
        assert(MotorBus_Result(&out) && out.ok && out.arm.id == 5+i &&
               out.arm.sample.position == positions[i] && (out.arm.valid & 1U) && out.arm.relative == 0);
    }
    MockFlash_Reset();
    boot_as(true);
    for (i = 0; i < ARM_AXES; ++i) encoder[5+i] = 0;
    puts("PASS saved teaching range: cold boot establishes three zero references without movement or race");
}

/* 独立仿造历史格式，确保新固件不会把 U10 当屏幕，也不改写旧参数。 */
static void check_old_display_profile(void)
{
    RaceConfig c;
    uint32_t record[256] = {0x32505847U, 1, 1, 0, 0, 8191, BOOT_MATCH};
    unsigned i, bit, tail = 7U + race_field_count;
    uint32_t crc = UINT32_MAX;
    unsigned writes;
    assert(tail < 256U);
    RaceConfig_Default(&c);
    c.screen_port = 5;
    c.diameter_um = 77888;
    record[3] = race_field_count;
    record[4] = RaceConfig_Hash(&c);
    for (i = 0; i < race_field_count; ++i)
        record[i+7] = (uint32_t)RaceConfig_Get(&c, &race_fields[i]);
    for (i = 1; i < tail; ++i) {
        crc ^= record[i];
        for (bit = 0; bit < 32; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
    }
    record[tail] = ~crc;
    MockFlash_Reset();
    assert(FlashStore_Program(PROFILE_SECTOR_A, 0, record, tail+1));
    writes = MockFlash_Writes();
    drain(PORT_PI);
    boot_as(true);
    command("cfg info\n", "applied=0");
    command("cfg get screen_port\n", "value=5");
    command("cfg get diameter_um\n", "value=77888");
    command("cfg begin\n", "state=begin");
    command("cfg bench 0\n", "reason=wiring");
    command("cfg discard\n", "state=discard");
    assert(!Screen_Start(&c, NULL, 0, 0, true, tick));
    assert(!strcmp(Screen_Error(), "screen_port"));
    assert(!FixedStart_Busy() && !RaceApp_Locked() && !drain(PORT_PI));
    assert(writes == MockFlash_Writes());
    puts("PASS legacy U10 screen: read back only, no auto start or display traffic on Pi port");
}

/* Simulate RoadDesk via the debug UART, including wheel polling and 100 Hz IMU. */
static int road_translation(char direction, unsigned mm)
{
    char cmd[64];
    bool running=false, done=false, stopped=false;
    unsigned frames=0;
    int delta=0;
    if (mm) sprintf(cmd,"locmove %c %u %u kf 0\n",direction,mm,mm<=12?20U:100U);
    else sprintf(cmd,"locmanual %c 20 kf 0\n",direction);
    inject(PORT_DEBUG,cmd,strlen(cmd));
    for (unsigned t=0;t<5000 && !stopped;++t) {
        if (!mm && t==700) inject(PORT_DEBUG,"stop\n",5);
        else if (t && t%100==0 && (mm || t<700)) inject(PORT_DEBUG,"keep\n",5);
        vehicle_tick();
        MotorNavigation nav=MotorBus_Navigation();
        if (nav.mode==(mm?NAV_MOVE:NAV_LOCK)) {
            assert(nav.source.mode==LOC_KALMAN && nav.line_xy);
            if (nav.report.kf_frames>frames) frames=nav.report.kf_frames;
        }
        if (wheel_rpm[1]) running=true;
        char *line=(char *)bytes;
        if (strstr(line,"ERR ")) fprintf(stderr,"%s%s",cmd,line);
        assert(!strstr(line,"ERR "));
        char *move=strstr(line,"MOVE done ");
        if (move) {
            /* The final aligned scan is published together with MOVE done. */
            frames=nav.report.kf_frames;
            assert(mm && strstr(move," loc=kf ") && strstr(move," line=1 "));
            assert(sscanf(move,"MOVE done goal=%*u delta=%d",&delta)==1);
            done=true;
        }
        if (strstr(line,"STOP frames")) stopped=true;
    }
    if (!running || !frames || !stopped || done!=(mm!=0) || abs(delta-(int)mm)>(mm<=12?1:3))
        fprintf(stderr,"%s running=%d frames=%u done=%d stopped=%d delta=%d\n",cmd,running,frames,done,stopped,delta);
    assert(running && frames && stopped && done==(mm!=0) && MotorBus_Idle());
    for (unsigned i=1;i<=4;++i) assert(!wheel_rpm[i]);
    return abs(delta-(int)mm);
}

static void check_road_translation(void)
{
    race_host_ticket=fp_host_ticket=0; /* No legacy race/fp heartbeats from earlier scenarios. */
    wire_delay=watch_chassis_only=true;
    idle_for(300);
    command("locmove f 0 20 kf 0\n","ERR");
    command("locmove f 1 20 enc 0\n","ERR");
    int travel_error=0, fine_error=0;
    for (const char *d="fblr";*d;++d) {
        assert(!road_translation(*d,0));
        for (unsigned mm=300;mm<=1000;mm+=700) {
            int error=road_translation(*d,mm);
            if (error>travel_error) travel_error=error;
        }
        for (unsigned mm=1;mm<=12;++mm) {
            int error=road_translation(*d,mm);
            if (error>fine_error) fine_error=error;
        }
    }
    printf("Simulated maximum travel error %d mm, visual error %d mm\n",travel_error,fine_error);
    assert(travel_error<=3 && fine_error<=1);
    wire_delay=watch_chassis_only=false;
    puts("PASS Kalman road: 4 manual, 8 distance, 48 visual shifts 1..12 mm, IMU and wheel feedback");
}

static void check_road_boot(void)
{
    RaceConfig c;
    char cmd[80];
    MockFlash_Reset();
    boot_as(true);
    RaceConfig_Default(&c);
    c.road_mode=1;
    c.strafe_pct=110; /* RoadDesk field calibration */
    c.axis[ARM_REACH].rpm=75;
    c.boot_md=90000;
    c.boot_rpm=20;
    c.torque_mnm=600;
    assert(!strcmp(RaceConfig_CheckBench(&c),"torque_calibration"));
    for (unsigned i=0;i<7;++i) c.kt[i]=1000;
    assert(!RaceConfig_CheckBench(&c));
    assert(!Profile_Save(&c,0,BOOT_TEACH_MARKS));
    encoder[5]=encoder[6]=encoder[7]=0;
    unsigned before=motor_moves;
    boot_as(true);
    for (unsigned i=0;i<5000 && FixedStart_Busy();++i) vehicle_tick();
    assert(!FixedStart_Busy() && !strcmp(FixedStart_Last(),"ready"));
    assert(motor_moves==before && !encoder[5] && !encoder[6] && !encoder[7]);
    command("arm 5 read\n","");
    for (unsigned i=0;i<400 && !strstr((char *)bytes,"abs_md=");++i) vehicle_tick();
    assert(Serial_Stats(PORT_IMU).baud==(uint32_t)c.imu_baud);
    assert(strstr((char *)bytes,"abs_md=0 ") && strstr((char *)bytes,"ma=500"));
    command("wheelorigin\n","DATUM wheel=4 initial=");
    assert(!strstr((char *)bytes,"initial=NA"));
    assert(!Axes_Overload(5,600) && Axes_Overload(5,601));
    check_road_translation();
    command("cfg hold 3 200\n","state=hold port=3 us=200");
    assert(TIM4->CCR1==200 && (TIM4->CCER & TIM_CCER_CC1E));
    command("cfg hold 3 199\n","ERR PARAM");
    command("cfg hold 2 200\n","ERR PARAM");
    assert(TIM4->CCR1==200);
    command("cfg hold 3 499\n","state=hold port=3 us=499");
    assert(TIM4->CCR1==499);
    command("pwm off\n","PWM off");
    puts("PASS tray PWM: CN3 200 and 499 us, reject 199 us and claw 200 us");
    /* Inject a stable 20-pulse residual after the main FD, then inspect the
     * second FD on the wire. An in-tolerance target must produce no FD. */
    before=motor_moves;
    command("arm 7 target 400 60\n","");
    for(unsigned t=0;t<350 && !arm_rpm[7];++t) vehicle_tick();
    assert(arm_rpm[7]>0 && last_arm_accel==(unsigned)c.emm_accel[6]);
    arm_target[7]-=20.0*65536/3200;
    for(unsigned t=0;t<3000 && !strstr((char *)bytes,"state=done");++t) {
        if(!(t%80)) inject(PORT_DEBUG,"keep\n",5);
        vehicle_tick();
    }
    assert(strstr((char *)bytes,"state=done") && strstr((char *)bytes,"rel=400"));
    assert(MotorBus_Idle() && motor_moves==before+2 && last_arm_accel==(unsigned)c.trim_accel[2]);
    command("arm 7 target 403 60\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=done");++t) vehicle_tick();
    assert(strstr((char *)bytes,"state=done") && strstr((char *)bytes,"rel=400"));
    assert(MotorBus_Idle() && motor_moves==before+2);
    check_manual_arm_done("arm 7 target 0 60\n",60);
    puts("PASS road Emm: one fresh residual correction, distinct ramp, no FD within tolerance");
    check_manual_arm_done("arm 6 target -2200 20\n",20);
    check_manual_arm_done("arm 5 target 80 20\n",20);
    /* Old 10/30 RPM jog rules and the legacy DROP protocol must not reach RoadDesk. */
    check_manual_arm_done("arm 5 jog +32 60\n",60);
    check_manual_arm_done("arm 5 target 80 120\n",120);
    command("drop fixed 0 1 2 1 90 10 25 1 2 3 4 5 6\n","ERR legacy");
    sprintf(cmd,"fold %lu 76\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"reason=speed");
    sprintf(cmd,"fold %lu 75\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"FOLD state=checking");
    for(unsigned t=0;t<5000 && !strstr((char *)bytes,"FOLD state=done");++t) {
        if (!(t%80)) inject(PORT_DEBUG,"keep\n",5);
        vehicle_tick();
    }
    assert(strstr((char *)bytes,"FOLD state=done") && MotorBus_Idle() && last_arm_speed==75);
    sprintf(cmd,"cfg origin %lu\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"DATUM state=origin");
    /* Simulate a two-pulse overrun with a healthy encoder after an accepted move. */
    assert(c.axis[ARM_LIFT].max==160);
    check_manual_arm_rejected("arm 6 target 161 20\n","reason=range");
    check_manual_arm_done("arm 6 target 140 20\n",20);
    command("arm 6 target 160 20\n","");
    for(unsigned t=0;t<350 && !arm_rpm[6];++t) vehicle_tick();
    assert(arm_rpm[6]>0);
    encoder[6]=arm_target[6]+2.0*65536/3200;
    arm_target[6]=encoder[6];
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"reason=limit");++t) {
        if (!(t%80)) inject(PORT_DEBUG,"keep\n",5);
        vehicle_tick();
    }
    assert(strstr((char *)bytes,"reason=limit rel=162"));
    for(unsigned t=0;t<500 && !MotorBus_Idle();++t) vehicle_tick();
    assert(MotorBus_Idle() && !arm_rpm[6]);
    command("arm 6 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    assert(strstr((char *)bytes,"rel=162"));
    check_manual_arm_rejected("arm 6 target 150 20\n","reason=range");
    puts("PASS road soft limit: stop, retain healthy reference, refuse motion outside bounds");
    encoder[6]=arm_target[6]=encoder[6]-22.0*65536/3200;
    check_manual_arm_done("arm 6 target 0 20\n",20);
    /* In-flight stop must leave real shaft feedback and the original zero available. */
    command("arm 7 target 2400 20\n","");
    for(unsigned t=0;t<1000 && !arm_rpm[7];++t) {
        if (!(t%80))inject(PORT_DEBUG,"keep\n",5);
        vehicle_tick();
    }
    assert(arm_rpm[7]);
    for(unsigned t=0;t<90;++t) vehicle_tick();
    command("stop\n","");
    for(unsigned t=0;t<1000 && !MotorBus_Idle();++t) vehicle_tick();
    assert(!arm_rpm[7] && MotorBus_Idle());
    command("arm 7 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    MotorOutcome stopped;
    assert(MotorBus_Result(&stopped) && stopped.ok && (stopped.arm.valid&1U) &&
           stopped.arm.relative>0 && stopped.arm.relative<2400);
    command("cfg begin\n","state=begin");
    command("cfg set torque_mnm 499\n","state=set");
    c.torque_mnm=499;
    sprintf(cmd,"cfg bench %lu\n",(unsigned long)RaceConfig_Hash(&c));
    command(cmd,"state=bench");
    check_manual_arm_rejected("arm 7 target 80 20\n","reason=overload");
    command("arm 7 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    MotorOutcome after_load;
    assert(MotorBus_Result(&after_load) && after_load.ok && (after_load.arm.valid&1U) &&
           after_load.arm.relative==stopped.arm.relative);
    command("arm 7 target 80 121\n","reason=speed");
    command("arm 7 target 99500 20\n","reason=range");
    command("cfg hold 1 1500\n","ERR PARAM");
    command("race go\n","ERR legacy");
    command("manual f 20 live\n","");
    bool overloaded=false;
    for(unsigned t=0;t<1400;++t) {
        if (!(t%80)) inject(PORT_DEBUG,"keep\n",5);
        vehicle_tick();
        if (strstr((char *)bytes,"ERR DRIVE overload")) overloaded=true;
        if (overloaded && MotorBus_Idle()) break;
    }
    assert(overloaded && MotorBus_Idle());
    for(unsigned wheel=1;wheel<=4;++wheel) assert(!wheel_rpm[wheel]);
    /* No permanent datum and no volatile reference after a software reset. */
    boot_as(false);
    before=motor_moves;
    sprintf(cmd,"cfg confirm %lu\n",(unsigned long)Profile_Saved()->hash);
    command(cmd,"state=checking");
    for(unsigned t=0;t<1000 && FixedStart_Busy();++t) vehicle_tick();
    assert(strstr((char *)bytes,"state=ready") && strstr((char *)bytes,"refs=7") && motor_moves==before);
    command("arm 6 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    assert(strstr((char *)bytes,"rel=0 "));
    MockFlash_Reset();
    boot_as(true);
    for (unsigned i=5;i<=7;++i) encoder[i]=arm_target[i]=0;
    puts("PASS road: boot encoder, datum restore, torque, global travel, no radar");
}

static void check_permanent_datum(void)
{
    RaceConfig c;
    const int32_t counts[3]={65024,10240,20480};
    char verify[48], confirm[48], read[24];
    unsigned before=motor_moves;
    MockFlash_Reset();
    boot_as(true);
    RaceConfig_Default(&c);
    c.road_mode=1;
    c.folded_rotate=c.safe_lift=c.folded_reach=0;
    c.boot_rpm=5;
    c.boot_signs=0;
    for(unsigned i=0;i<3;++i) {
        c.datum_md[i]=(int32_t)(((uint64_t)counts[i]*360000U+32768U)/65536U);
        encoder[5+i]=arm_target[5+i]=counts[i];
    }
    assert(!Profile_Save(&c,0,BOOT_TEACH_MARKS));
    sprintf(verify,"cfg verify %lu\n",(unsigned long)RaceConfig_Hash(&c));
    sprintf(confirm,"cfg confirm %lu\n",(unsigned long)RaceConfig_Hash(&c));
    encoder[6]=arm_target[6]=counts[1]+1660; /* 81 pulses, rejects before any axis moves */
    boot_as(true);
    for(unsigned t=0;t<3000 && FixedStart_Busy();++t) vehicle_tick();
    assert(strstr((char *)bytes,"ERR DATUM id=6 reason=datum_range"));
    assert(motor_moves==before && MotorBus_Idle());
    /* Manual acceptance after a failed cold start must not home or redefine the zero. */
    unsigned generation=Profile_Saved()->generation;
    command(confirm,"state=checking");
    for(unsigned t=0;t<1000 && FixedStart_Busy();++t) vehicle_tick();
    assert(strstr((char *)bytes,"state=ready") && strstr((char *)bytes,"refs=7"));
    assert(motor_moves==before && !FixedStart_Failed() && MotorBus_Idle());
    assert(Profile_Saved()->generation==generation && Profile_Saved()->hash==RaceConfig_Hash(&c));
    command("arm 6 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    assert(strstr((char *)bytes,"rel=81 "));
    encoder[5]=arm_target[5]=counts[0]+1638; /* 80 pulses, crosses encoder wrap */
    encoder[6]=arm_target[6]=counts[1]-820;
    encoder[7]=arm_target[7]=counts[2]+410;
    boot_as(false);
    assert(!FixedStart_Busy() && motor_moves==before);
    boot_as(true);
    bool undershot=false;
    for(unsigned t=0;t<9000 && FixedStart_Busy();++t) {
        vehicle_tick();
        if (!undershot && motor_moves==before+1 && arm_rpm[6]>0) {
            arm_target[6]-=4.0*65536/3200;
            undershot=true;
        }
    }
    assert(strstr((char *)bytes,"state=ready") && strstr((char *)bytes,"refs=7") && motor_moves==before+4);
    for(unsigned i=0;i<3;++i) {
        sprintf(read,"arm %u read\n",5+i);
        command(read,"");
        for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
        assert(strstr((char *)bytes,"rel=0 "));
    }
    check_manual_arm_done("arm 6 target -300 20\n",20);
    before=motor_moves;
    command(verify,"state=checking");
    for(unsigned t=0;t<3000 && FixedStart_Busy();++t) vehicle_tick();
    assert(strstr((char *)bytes,"reason=datum_range") && motor_moves==before);
    command("arm 6 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    assert(strstr((char *)bytes,"rel=-300 "));
    check_manual_arm_done("arm 6 target -3500 20\n",20);
    before=motor_moves;
    command(confirm,"state=checking");
    for(unsigned t=0;t<1000 && FixedStart_Busy();++t) vehicle_tick();
    assert(strstr((char *)bytes,"state=ready") && strstr((char *)bytes,"refs=7") && motor_moves==before);
    command("arm 6 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    assert(strstr((char *)bytes,"rel=-3500 "));
    /* After reset use the saved direction, even if automatic homing is off. */
    c.boot_rpm=0;
    c.boot_signs=2;
    assert(!Profile_Save(&c,0,BOOT_TEACH_MARKS));
    sprintf(confirm,"cfg confirm %lu\n",(unsigned long)RaceConfig_Hash(&c));
    encoder[6]=arm_target[6]=counts[1]+6144;
    boot_as(false);
    command(confirm,"state=checking");
    for(unsigned t=0;t<1000 && FixedStart_Busy();++t) vehicle_tick();
    assert(strstr((char *)bytes,"refs=7") && motor_moves==before);
    command("arm 6 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    assert(strstr((char *)bytes,"rel=-300 "));
    /* Actual global range still applies. Failure cannot publish partial coordinates. */
    encoder[6]=arm_target[6]=counts[1]-6144;
    boot_as(false);
    command(confirm,"state=checking");
    for(unsigned t=0;t<1000 && FixedStart_Busy();++t) vehicle_tick();
    assert(strstr((char *)bytes,"ERR DATUM id=6 reason=range") && motor_moves==before);
    command("arm 5 read\n","");
    for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
    assert(strstr((char *)bytes,"rel=NA "));
    puts("PASS manual confirm: +81 pulses accepted, -3500 retained, no homing or Flash write");
    /* The mechanical zero stays at counts[1], even after parking at +528. */
    c.axis[ARM_LIFT].max=1000;
    c.safe_lift=528;
    c.boot_rpm=5;
    c.boot_signs=0;
    assert(!Profile_Save(&c,0,BOOT_TEACH_MARKS));
    for(unsigned i=0;i<3;++i) encoder[5+i]=arm_target[5+i]=counts[i];
    encoder[6]=arm_target[6]=counts[1]+4096;
    boot_as(true);
    for(unsigned t=0;t<3000 && FixedStart_Busy();++t) vehicle_tick();
    assert(strstr((char *)bytes,"reason=datum_range") && motor_moves==before);
    for(unsigned pass=0;pass<3;++pass) {
        if (!pass) encoder[6]=arm_target[6]=counts[1];
        if (pass==2) {
            c.boot_signs=2;
            assert(!Profile_Save(&c,0,BOOT_TEACH_MARKS));
            encoder[6]=arm_target[6]=counts[1]-10813;
        }
        boot_as(true);
        for(unsigned t=0;t<10000 && FixedStart_Busy();++t) vehicle_tick();
        assert(strstr((char *)bytes,"state=ready") && strstr((char *)bytes,"refs=7"));
        command("arm 6 read\n","");
        for(unsigned t=0;t<500 && !strstr((char *)bytes,"state=read");++t) vehicle_tick();
        assert(strstr((char *)bytes,"rel=528 "));
    }
    puts("PASS lift home: zero to +528, restart at +528, reversed phase and excluded gap");
    MockFlash_Reset();
    boot_as(true);
    for(unsigned i=5;i<=7;++i) encoder[i]=arm_target[i]=0;
    puts("PASS permanent arm datum: 81 pulse reject, 80 pulse cold homing, wrap and retained coordinates");
}

static void check_boot_modes(void)
{
    RaceConfig c;
    unsigned long hash;
    char line[80];
    unsigned i, before;
    check_teach_boot();
    check_road_boot();
    check_permanent_datum();
    check_old_display_profile();
    /* 模拟旧版待赛存档，仍可读回，但不能自动准备、试动或重新下发。 */
    MockFlash_Reset();
    boot_as(true);
    RaceConfig_Default(&c);
    c.servo[CLAW].port = 1;
    c.servo[TRAY].port = 3;
    c.servo[SCANNER].port = 2;
    assert(!Profile_Save(&c, 8191, BOOT_MATCH));
    boot_as(true);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    command("cfg info\n", "applied=0");
    command("cfg get servo[0].port\n", "value=1");
    command("cfg pulse 1 1500\n", "ERR PARAM");
    command("cfg begin\n", "state=begin");
    command("cfg bench 0\n", "reason=wiring");
    command("cfg apply 0\n", "reason=wiring");
    command("cfg discard\n", "state=discard");
    command("cfg begin\n", "state=begin");
    command("cfg set servo[0].port 2\n", "state=set");
    command("cfg set servo[1].port 1\n", "state=set");
    command("cfg set servo[2].port 3\n", "state=set");
    command("cfg bench 0\n", "reason=wiring"); /* 1、2、3 也不能把料盘和雷达互换 */
    command("cfg discard\n", "state=discard");
    assert(!Servo_Busy());
    puts("PASS legacy servo wiring: kept readable, no auto start, pulse, teaching or apply");

    MockFlash_Reset();
    boot_as(true);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    command("cfg info\n", "applied=0 saved=0 gen=0");
    RaceConfig_Default(&c);
    c.travel_rpm = 150;
    c.folded_rotate = 55; /* 基准在收车点，档案原点在别处 */
    command("cfg begin\n", "state=begin");
    command("cfg set travel_rpm 150\n", "state=set");
    command("cfg set folded_rotate 55\n", "state=set");
    for (i=0; i<3; ++i) {
        c.axis[i].rpm = 200;
        sprintf(line,"cfg set axis[%u].rpm 200\n",i);
        command(line,"state=set");
    }
    hash = (unsigned long)RaceConfig_Hash(&c);
    sprintf(line,"cfg apply %lu\n",hash);
    command(line,"state=applied");
    command("cfg save 0 8191 2\n","ERR PARAM");
    sprintf(line,"cfg save %lu 8191 2\n",hash);
    sprintf(line,"cfg save %lu 0 2\n",hash);
    command(line,"reason=profile_unmeasured");
    sprintf(line,"cfg save %lu 0 0\n",hash);
    command(line,"state=saved");
    boot_as(true);
    command("cfg get folded_rotate\n", "value=55");
    command("cfg info\n","applied=1");
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    sprintf(line,"cfg save %lu 4 1\n",hash);
    command(line,"boot=1");
    display_port = PORT_SCREEN;
    simulated_zone = 1;
    wire_delay = full_timing = true;
    encoder[5] = 71025;
    encoder[6] = -11234;
    encoder[7] = 634;
    boot_as(true);
    command("manual f 10\n","ERR DATUM reason=busy");
    idle_for(2600);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    /* 只认标记，不进入比赛。确认三轴定位功能也可由上位机单独触发。 */
    sprintf(line,"cfg datum %lu\n",hash);
    command(line,"state=checking");
    idle_for(600);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    sprintf(line,"cfg save %lu 8191 2\n",hash);
    command(line,"boot=2");
    before = MockFlash_Writes();
    boot_as(false);
    idle_for(2100);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    /* 读两遍时 6 轴漂移，不可部分生效。 */
    boot_as(true);
    idle_for(1640);
    encoder[6] += 4096;
    idle_for(1200);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    command("cfg info\n", "lastdatum=axis_moving lastaxis=6");
    boot_as(true);
    idle_for(3400);
    assert(RaceApp_Locked() && RaceApp_Standby()==1U);
    command("race status\n","zone=1 boot=1");
    command("cfg save 0 0 0\n","ERR PARAM");
    command("stop\n","RACE stopping");
    idle_for(50);
    assert(!RaceApp_Locked() && !RaceApp_Standby());
    /* 屏不就绪时拒绝同一个启动编号。屏恢复后仍须重新点击。 */
    bad_screen = true;
    boot_as(true);
    idle_for(3000);
    assert(RaceApp_Locked() && RaceApp_Standby()==3U);
    command("race status\n","state=armed stage=check ready=0");
    const char *ticket = strstr((char *)bytes,"ticket=");
    assert(ticket);
    sprintf(line,"race go %lu %lu\n",hash,strtoul(ticket+7,NULL,10));
    command(line,"reason=host_not_ready");
    bad_screen = false;
    idle_for(2700);
    assert(RaceApp_Locked() && RaceApp_Standby()==1U);
    start_race_host(hash);
    for (i=0; i<180100 && RaceApp_Locked(); ++i) vehicle_tick();
    assert(!RaceApp_Locked());
    command("race status\n","state=done");
    assert(strstr((char *)bytes,"pick=12 put=12") && strstr((char *)bytes,"x=2250 y=2250"));
    command("cfg get zone\n","value=1");
    assert(before == MockFlash_Writes());
    wire_delay = false;
    puts("PASS cold boot: restore, datum, nonzero folded offset, host cancel, soft reset, drift, delayed display, explicit host start, 12+12");
}
