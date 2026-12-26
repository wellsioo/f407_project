#include "debug_devices.h"
#include "board.h"
#include "console.h"
#include "attitude.h"
#include "race_config.h"
#include "servo_pwm.h"
#include "dispatch.h"
#include <string.h>

/* The optional U12 bench input only accepts task codes, never commands. */
static bool qr_on;
static LineReader qr_reader;

static void submit_code(char *text, uint32_t now)
{
    MissionInput input = {{0}};
    (void)now;
    if (strlen(text) == sizeof(input.text) - 1U)
        memcpy(input.text, text, sizeof(input.text));
    if (!Dispatch_SubmitCode(&input)) Console_Print("ERR task code\r\n");
}

void DebugDevices_ReportCodes(void)
{
    Mission result;
    while (Dispatch_TakeReview(&result)) {
        if (result.phase == MISSION_VALID)
            Console_Print("TASK %s storage2=%u%u%u\r\n", result.input.text,
                          (unsigned)result.plan.storage[1][0], (unsigned)result.plan.storage[1][1],
                          (unsigned)result.plan.storage[1][2]);
        else Console_Print("ERR task code\r\n");
    }
}

static void report_probe(void)
{
    ProbeResult result;
    if (!Attitude_TakeProbe(&result)) return;
    if (result.interrupted) {
        Console_Print("PROBE stale\r\n");
        return;
    }
    Console_Print("PROBE done drift_md=%ld span_md=%lu peak_mdps=%lu angles=%lu gyros=%lu bad=%lu "
                  "xy=%s ix=%ld iy=%ld rawx=%ld rawy=%ld\r\n",
                  (long)result.drift_md, (unsigned long)result.span_md,
                  (unsigned long)result.peak_mdps, (unsigned long)result.angles,
                  (unsigned long)result.gyros, (unsigned long)result.bad, result.xy.status,
                  (long)result.xy.x, (long)result.xy.y, (long)result.xy.raw_x, (long)result.xy.raw_y);
}

static void report_imu(void)
{
    JY901S imu;
    uint32_t now;
    if (!Attitude_Read(&imu)) {
        Console_Print("IMU off\r\n");
        return;
    }
    now = Board_Millis(); /* The sensor task may have run during command parsing. */
    Console_Print("IMU baud=%lu frames=%lu angles=%lu bad=%lu angle_fresh=%u gyro_fresh=%u "
                  "roll_md=%ld pitch_md=%ld yaw_md=%ld gyro_z_mdps=%ld epoch=%lu\r\n",
                  (unsigned long)Serial_Stats(PORT_IMU).baud,
                  (unsigned long)imu.valid_frames, (unsigned long)imu.angle_frames,
                  (unsigned long)imu.checksum_errors,
                  (unsigned)JY901S_AngleFresh(&imu, now, 500U),
                  (unsigned)(imu.gyro_frames != 0U && now - imu.gyro_ms <= 500U),
                  (long)(imu.angle_deg[0] * 1000.0f), (long)(imu.angle_deg[1] * 1000.0f),
                  (long)(imu.angle_deg[2] * 1000.0f), (long)(imu.gyro_dps[2] * 1000.0f),
                  (unsigned long)imu.yaw_epoch);
    Console_Print("IMUSTAT ready=%u yaw_ms=%ld gyro_ms=%ld gyros=%lu phase_md=%ld "
                  "accels=%lu acc_ms=%ld xy=%s\r\n",
                  (unsigned)(JY901S_AngleFresh(&imu, now, IMU_CONTROL_AGE_MS) &&
                             imu.gyro_frames && now - imu.gyro_ms <= IMU_CONTROL_AGE_MS),
                  imu.angle_frames ? (long)(now-imu.angle_ms) : -1L,
                  imu.gyro_frames ? (long)(now-imu.gyro_ms) : -1L,
                  (unsigned long)imu.gyro_frames, (long)(imu.yaw_unwrapped_deg*1000.0f),
                  (unsigned long)imu.accel_frames, imu.accel_frames ? (long)(now-imu.accel_ms) : -1L,
                  Attitude_XYReady());
}

bool DebugDevices_Command(unsigned argc, char **v, uint32_t now)
{
    uint32_t n, pulse;
    if (!strcmp(v[0], "code") && argc == 2U) {
        submit_code(v[1], now);
        return true;
    }
    if (!strcmp(v[0], "imu") && argc == 1U) {
        report_imu();
        return true;
    }
    if (argc == 2U && !strcmp(v[0],"imu") && !strcmp(v[1],"test")) {
        Console_Print(Attitude_StartProbe() ? "PROBE running\r\n" : "PROBE stale\r\n");
        return true;
    }
    if (!strcmp(v[0], "imu") && (argc == 2U || argc == 3U) && !strcmp(v[1], "on")) {
        n = (uint32_t)RaceConfig_Find("imu_baud")->initial;
        if (argc == 3U && !Console_Number(v[2], 921600U, &n)) return false;
        if (!Attitude_Open(n)) return false;
        report_probe();
        report_imu();
        return true;
    }
    if (!strcmp(v[0], "qr") && argc == 2U && Console_Number(v[1], 115200U, &n)) {
        if (!Serial_Open(PORT_QR, n)) return false;
        memset(&qr_reader, 0, sizeof(qr_reader));
        qr_on = true;
        Console_Print("QR U12 ASCII RX baud=%lu\r\n", (unsigned long)n);
        return true;
    }
    if (!strcmp(v[0], "pwm") && argc == 2U && !strcmp(v[1], "status")) {
        uint16_t us[PWM_COUNT];
        unsigned mask = Servo_Readback(us);
        Console_Print("PWMSTAT mask=%u claw=%u radar=%u tray=%u\r\n",
                      mask, (unsigned)us[PWM_CLAW], (unsigned)us[PWM_RADAR], (unsigned)us[PWM_TRAY]);
        return true;
    }
    if (!strcmp(v[0], "pwm") && argc == 2U && !strcmp(v[1], "off")) {
        Servo_Stop();
        Console_Print("PWM off\r\n");
        return true;
    }
    if (!strcmp(v[0], "pwm") && argc == 3U && Console_Number(v[1], PWM_COUNT, &n)
        && n && Console_Number(v[2], 19999U, &pulse)) {
        if (!Servo_Pulse((PwmPort)(n - 1U), (uint16_t)pulse, now)) {
            Console_Print("ERR PWM disabled/busy/out of limits\r\n");
        } else Console_Print("PWM bench 1000ms\r\n");
        return true;
    }
    return false;
}

void DebugDevices_Poll(uint32_t now)
{
    Servo_Poll(now);
    report_probe();
    if (qr_on && Serial_CanWrite(PORT_QR)) qr_on = false; /* U12 已切换为屏幕 */
    if (qr_on) Console_Poll(PORT_QR, &qr_reader, submit_code, now);
    DebugDevices_ReportCodes();
}
