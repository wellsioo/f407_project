#include "bench.h"
#include "runtime.h"
#include "board.h"
#include "console.h"
#include "debug_devices.h"
#include "debug_motion.h"
#include "debug_arm.h"
#include "debug_race.h"
#include "process_test.h"
#include "fixed_start.h"
#include "race_app.h"
#include "fault_log.h"
#include "robot_config.h"
#include <string.h>

static LineReader debug_reader;
static uint32_t last_led, last_alive;
static bool alive_enabled = true;

static void status(uint32_t now)
{
    Console_Print("GONGXUN v3.0 BENCH tick_ms=%lu clock=PLL sys=%lu hclk=%lu "
                  "pclk1=%lu pclk2=%lu reset_csr=%08lX\r\n",
                  (unsigned long)now, (unsigned long)BOARD_CORE_HZ,
                  (unsigned long)BOARD_CORE_HZ, (unsigned long)BOARD_PCLK1_HZ,
                  (unsigned long)BOARD_PCLK2_HZ,
                  (unsigned long)Board_ResetFlags());
}

static void command(char *line, uint32_t now)
{
    unsigned argc = 0U;
    char *argv[14]; /* 放料调试准备最多 13 项，多余参数必须拒绝。 */
    if (!strncmp(line,"drop R ",7)) {
        ProcessTest_PcLine(line+5,now);
        return;
    }
    char *token = strtok(line, " ");
    while (token && argc < sizeof(argv)/sizeof(argv[0])) {
        argv[argc++] = token;
        token = strtok(NULL, " ");
    }
    if (!argc) return;
    if (argc == 1U && !strcmp(argv[0], "ping")) {
        Console_Print("PONG\r\n");
    } else if (argc == 1U && !strcmp(argv[0], "rtos")) {
        Runtime_Report();
    } else if (argc == 1U && !strcmp(argv[0], "status")) {
        status(now);
    } else if (argc == 1U && !strcmp(argv[0], "help")) {
        Console_Print("race status/dry/ready/trial/blind/segment/chassis/go/stop\r\n"
                      "cfg info/get/begin/set/bench/apply/discard/pulse/hold | fault [clear] | screen test/clear\r\n");
        Console_Print("cfg save hash mask mode | cfg datum hash | sight n view code hash\r\n");
        Console_Print("ping/status/rtos/ports | alive on/off | code <task> | qr <baud>\r\n"
                      "imu [on [baud]/test] | xy start/read/end\r\n");
        Console_Print("zdt <id> ver/mv/enc/speed/pos/flags/homeflags/opt/hb/both/cfg\r\n"
                      "wheels | jog <1..4> +/- [pulses] | pwm off\r\n");
        Console_Print("nav | gain lock/turn P100 [I100] D100 | scale 50..150 | turn ccw/cw 5..%u 5..200\r\n",
                      BENCH_TURN_MAX_DEG);
        Console_Print("mix f left ccw | signs +-+-\r\n"
                      "spin 1..4 +/- 1..20turns 10..200rpm | keep\r\n"
                      "step <dir> [1..256] | drive <dir> <1..15> | hold <f/b/l/r> <rpm>\r\n");
        Console_Print("move <f/b/l/r> 10..5000mm 5..200rpm [live/lock/xy] | manual dir rpm [live/lock/xy] | keep\r\n");
        Console_Print("fp listen/status/go/stop/finish | fp ready <x_mm> <y_mm> <cw_cdeg> <hash>\r\n");
        Console_Print("fp drivecheck x_mm y_mm cw_cdeg hash rpm\r\n");
        Console_Print("pidiag <id> <mode> <zone> <slot> | pidiag stop\r\n");
        Console_Print("arm <5..7> read/zero/clear/mark/run/jog/goto/target\r\n");
        Console_Print("fold <hash> <5..30 rpm> | keep | stop\r\n");
    } else if (argc == 1U && !strcmp(argv[0], "ports")) {
        unsigned i;
        for (i = 0; i < PORT_COUNT; ++i) {
            PortStats s = Serial_Stats((Port)i);
            Console_Print("UART%u baud=%lu rx=%lu tx=%lu err=%lu lost=%lu busy=%lu\r\n",
                          i+1U, (unsigned long)s.baud, (unsigned long)s.rx_bytes,
                          (unsigned long)s.tx_bytes, (unsigned long)s.rx_errors,
                          (unsigned long)s.rx_dropped, (unsigned long)s.tx_rejected);
        }
    } else if (argc == 2U && !strcmp(argv[0], "alive") &&
               (!strcmp(argv[1],"on") || !strcmp(argv[1],"off"))) {
        alive_enabled = !strcmp(argv[1],"on");
        Console_Print("OK\r\n");
    } else if (!token && DebugRace_Command(argc, argv, now)) {
        return;
    } else if (RaceApp_Locked() && !(argc == 1 &&
               (!strcmp(argv[0], "nav") || !strcmp(argv[0], "imu") || !strcmp(argv[0], "fault")))) {
        Console_Print("ERR RACE locked, only status and stop allowed\r\n");
    } else if (!token && !strcmp(argv[0],"arm")) {
        DebugArm_Command(argc, argv, now);
    } else if (token || (!DebugDevices_Command(argc, argv, now) &&
                         !DebugMotion_Command(argc, argv, now))) {
        Console_Print("ERR command/argument/state, try help\r\n");
    }
}

void Bench_Init(void)
{
    char fault_line[FAULT_LINE_SIZE];
    DebugRace_Init();
    FaultLog_Init();
    last_led = last_alive = Board_Millis();
    Console_Print("BOOT GONGXUN v3.0 USART1 115200 8N1. Type help.\r\n");
    status(last_led);
    DebugRace_Boot(last_led);
    if (FaultLog_Last()) {
        FaultLog_Format(fault_line, sizeof(fault_line));
        Console_Print("%s\r\n", fault_line);
    }
}

void Bench_Poll(void)
{
    uint32_t now = Board_Millis();
    RaceApp_Report(false);
    DebugRace_Poll(now);
    DebugMotion_Report();
    DebugDevices_Poll(now);
    Console_Poll(PORT_DEBUG, &debug_reader, command, now);
    DebugDevices_ReportCodes();
    if (FixedStart_Busy() || RaceApp_Standby() == 3U) {
        Board_SetLed(now % 240U < 120U);
    } else if (RaceApp_Standby()) {
        /* 每两秒闪一次或两次表示实际待发区。与普通 500 ms 心跳区分。 */
        uint32_t phase = now % 2000U;
        Board_SetLed(phase < 180U || (RaceApp_Standby() == 2U && phase >= 400U && phase < 580U));
    } else if (FixedStart_Failed() || RaceApp_FaultLatched()) {
        uint32_t phase = now % 1000U;
        Board_SetLed(phase < 100U || (phase >= 200U && phase < 300U));
    } else if (now - last_led >= 500U) {
        Board_ToggleLed();
        last_led = now;
    }
    if (alive_enabled && now - last_alive >= 1000U) {
        Console_Print("ALIVE %lu\r\n", (unsigned long)now);
        last_alive = now;
    }
}
