/* 不开串口。用真实按键状态机、寄存器模拟器和 Flash 字数组跑冷启动。 */
#include "mock_flash.h"
#include "profile_store.h"
#include "debug_race.h"
#include "fixed_start.h"
#include "key_check.h"

static void boot_as(bool power, uint8_t key)
{
    cold_boot = power;
    keys = key;
    assert(MotorBus_Idle() && !RaceApp_Locked() && !FixedStart_Busy());
    assert(MotorBus_References(NULL));
    DebugRace_Init();
    DebugRace_Boot(tick);
    drain(PORT_DEBUG);
}

static void idle_for(unsigned milliseconds, uint8_t press)
{
    unsigned before = motor_moves, i;
    keys = press;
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
    boot_as(true, 0);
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
    boot_as(false, 0);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    boot_as(true, 0);
    assert(FixedStart_Busy());
    idle_for(2500, 0);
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
        idle_for(500, 0);
        assert(MotorBus_Result(&out) && out.ok && out.arm.id == 5+i &&
               out.arm.sample.position == positions[i] && (out.arm.valid & 1U) && out.arm.relative == 0);
    }
    MockFlash_Reset();
    boot_as(true, 0);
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
    boot_as(true, 0);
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

static void check_boot_modes(void)
{
    RaceConfig c;
    unsigned long hash;
    char line[80];
    unsigned i, before;
    check_teach_boot();
    check_old_display_profile();
    /* 模拟旧版待赛存档，仍可读回，但不能自动准备、试动或重新下发。 */
    MockFlash_Reset();
    boot_as(true, 0);
    RaceConfig_Default(&c);
    c.servo[CLAW].port = 1;
    c.servo[TRAY].port = 3;
    c.servo[SCANNER].port = 2;
    assert(!Profile_Save(&c, 8191, BOOT_MATCH));
    boot_as(true, 0);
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
    boot_as(true, 0);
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
    command(line,"reason=key_unverified");
    command("cfg key 0\n","KEY state=idle");
    command("manual l 10\n","ERR KEY reason=busy");
    idle_for(12100, 0); /* 始终松开 */
    assert(!KeyCheck_Busy() && KeyCheck_Verified() == -1);
    command("cfg key 1\n","KEY state=idle");
    assert(active_input == 1U);
    idle_for(12100, 1); /* 始终按住或极性错误 */
    assert(!KeyCheck_Busy() && KeyCheck_Verified() == -1);
    idle_for(100, 0);
    assert(active_input == 0U);
    command("cfg key 2\n","KEY state=idle");
    assert(active_input == 2U);
    command("stop\n","ERR KEY reason=canceled");
    assert(active_input == 0U);
    assert(!KeyCheck_Busy() && KeyCheck_Verified() == -1);
    command("cfg key 0\n","KEY state=idle");
    idle_for(260, 0);
    idle_for(20, 1);
    idle_for(180, 0);
    assert(KeyCheck_Busy());
    idle_for(130, 1);
    idle_for(120, 0);
    assert(!KeyCheck_Busy() && KeyCheck_Verified() == 0);
    sprintf(line,"cfg save %lu 0 2\n",hash);
    command(line,"reason=profile_unmeasured");
    sprintf(line,"cfg save %lu 0 0\n",hash);
    command(line,"state=saved");
    boot_as(true,0);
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
    boot_as(true,0);
    command("manual f 10\n","ERR DATUM reason=busy");
    idle_for(2600,0);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    /* 只认标记，不进入比赛。确认三轴定位功能也可由上位机单独触发。 */
    sprintf(line,"cfg datum %lu\n",hash);
    command(line,"state=checking");
    idle_for(600,0);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    sprintf(line,"cfg save %lu 8191 2\n",hash);
    command(line,"reason=key_unverified");
    command("cfg key 0\n","KEY state=idle");
    idle_for(260, 0);
    idle_for(120, 1);
    idle_for(120, 0);
    command(line,"boot=2");
    before = MockFlash_Writes();
    boot_as(false,0);
    idle_for(2100,0);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    boot_as(true,1);
    idle_for(2300,0);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    boot_as(true,0);
    idle_for(300,0);
    idle_for(100,1);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    /* 读两遍时 6 轴漂移，不可部分生效。 */
    boot_as(true,0);
    idle_for(1640,0);
    encoder[6] += 4096;
    idle_for(1200,0);
    assert(!FixedStart_Busy() && !RaceApp_Locked());
    command("cfg info\n", "lastdatum=axis_moving lastaxis=6");
    boot_as(true,0);
    idle_for(3400,0);
    assert(RaceApp_Locked() && RaceApp_Standby()==1U);
    command("race status\n","zone=1 boot=1");
    command("cfg save 0 0 0\n","ERR PARAM");
    idle_for(4100,1);
    assert(!RaceApp_Locked() && !RaceApp_Standby());
    /* 正常开机后等待屏就绪。在未就绪时点按不会记住一个待发的启动请求。 */
    simulated_zone = 2;
    bad_screen = true;
    boot_as(true,0);
    idle_for(3000,0);
    assert(RaceApp_Locked() && RaceApp_Standby()==3U);
    idle_for(150,1);
    idle_for(50,0);
    bad_screen = false;
    idle_for(2700,0);
    assert(RaceApp_Locked() && RaceApp_Standby()==1U);
    /* 抖动与 0.8~1.5 s 之间的误按都不能发车。 */
    idle_for(10,1);
    idle_for(100,0);
    idle_for(950,1);
    idle_for(60,0);
    assert(RaceApp_Standby()==1U);
    idle_for(1840,1);
    idle_for(100,0);
    assert(RaceApp_Standby()==2U);
    command("race status\n","zone=2 boot=1");
    idle_for(110,1);
    keys = 0;
    for (i=0; i<60; ++i) vehicle_tick();
    assert(RaceApp_Locked() && !RaceApp_Standby());
    for (i=0; i<180100 && RaceApp_Locked(); ++i) vehicle_tick();
    assert(!RaceApp_Locked());
    command("race status\n","state=done");
    assert(strstr((char *)bytes,"pick=12 put=12") && strstr((char *)bytes,"x=2250 y=150"));
    command("cfg get zone\n","value=1");
    assert(before == MockFlash_Writes());
    wire_delay = false;
    puts("PASS cold boot: restore, datum, nonzero folded offset, KEY cancel/soft reset, drift, delayed display, single KEY, zone 2, 12+12");
}
