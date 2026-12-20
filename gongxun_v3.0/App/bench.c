#include "bench.h"
#include "runtime.h"
#include "board.h"
#include "console.h"
#include "debug_devices.h"
#include "debug_motion.h"
#include "debug_arm.h"
#include "debug_race.h"
#include "race_app.h"
#include "fault_log.h"
#include <string.h>

static LineReader debug_reader;
static uint32_t last_led, last_alive;
static bool alive_enabled = true;

static void status(uint32_t now)
{
    Console_Print("GONGXUN v3.0 BENCH tick_ms=%lu clock=PLL sys=%lu hclk=%lu "
                  "pclk1=%lu pclk2=%lu reset_csr=%08lX keys=%u\r\n",
                  (unsigned long)now, (unsigned long)BOARD_CORE_HZ,
                  (unsigned long)BOARD_CORE_HZ, (unsigned long)BOARD_PCLK1_HZ,
                  (unsigned long)BOARD_PCLK2_HZ,
                  (unsigned long)Board_ResetFlags(), (unsigned)Board_ReadKeys());
}

static void command(char *line, uint32_t now)
{
    unsigned argc = 0U;
    char *argv[5];
    char *token = strtok(line, " ");
    while (token && argc < 5U) {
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
        Console_Print("race status | race dry <code> <0..3> | race ready <hash> | race trial/blind <1..24> <code> <hash> | stop\r\n"
                      "cfg info/get/begin/set/apply/discard/pulse/hold | fault [clear] | screen test <code> <pick> <put> | screen clear\r\n");
        Console_Print("sight <1..24> <src/dst/verify> <code> <hash>\r\n");
        Console_Print("ping | status | rtos | ports | alive on/off | code <task> | qr <baud>\r\n"
                      "imu [on [baud]/test]\r\n");
        Console_Print("zdt <id> ver/mv/enc/speed/pos/flags/homeflags/opt/hb/both/cfg\r\n"
                      "wheels | jog <1..4> +/- [pulses] | stop | pwm off | pwm <1..4> <us>\r\n");
        Console_Print("nav | gain <lock/turn> <P x100> <D x100> | scale <50..150> | turn <ccw/cw> <5..180 deg> <5..180 rpm> | keep\r\n");
        Console_Print("mix <f> <left> <ccw> | signs <FL FR RL RR as 4 signs>\r\n"
                      "step <f/b/l/r/ccw/cw> [1..256 pulses, default 256] | drive <dir> <1..15 rpm> | hold <f/b/l/r> <rpm>\r\n");
        Console_Print("move <f/b/l/r> <10..5000 mm> <5..180 rpm> [live/lock] | manual <dir> [1..180 rpm] [live/lock] | keep\r\n");
        Console_Print("arm <5..7> read/zero/clear | mark a/b | run +/- <5..30 rpm> | jog +/-<1..256> <5..30 rpm> | goto 0/a/b <rpm>\r\n");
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
    if (RaceApp_FaultLatched()) {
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
