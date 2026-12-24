#include "attitude.h"
#include "chassis.h"
#include "runtime.h"
#include "board.h"
#include "serial.h"
#include <math.h>
#include <string.h>

static JY901S imu;
static ImuXY xy;
/* 总线任务可抢占传感器任务，只向其发布完整的同帧位移。 */
static struct {
    int32_t x, y;
    uint32_t stamp;
    bool valid;
} motion;
static XYResult manual_result;
static HeadingSample heading;
static bool enabled, probe_ready;
static ProbeResult result;
static struct {
    bool running;
    uint32_t start_ms, angles, gyros, bad;
    float origin, low, high, peak_rate;
} probe;

const char *Attitude_XYReady(void)
{
    const char *issue;
    Runtime_Lock();
    issue = ImuXY_Ready(&xy, Board_Millis());
    Runtime_Unlock();
    return issue ? issue : "ready";
}

const char *Attitude_BeginMoveXY(void)
{
    const char *error;
    Runtime_Lock();
    ImuXY_Begin(&xy, XY_MOVE, Board_Millis());
    error = xy.run[XY_MOVE].error;
    motion.valid = false;
    Runtime_Unlock();
    return error;
}

bool Attitude_MoveSample(uint32_t now, int32_t *x, int32_t *y, uint32_t *stamp)
{
    bool valid;
    Runtime_Lock();
    valid = motion.valid && now - motion.stamp <= 25U;
    *x = motion.x;
    *y = motion.y;
    if (stamp) *stamp = motion.stamp;
    Runtime_Unlock();
    return valid;
}

XYResult Attitude_EndMoveXY(void)
{
    XYResult snapshot;
    Runtime_Lock();
    snapshot = ImuXY_End(&xy, XY_MOVE, Board_Millis());
    motion.valid = false;
    Runtime_Unlock();
    return snapshot;
}

void Attitude_BeginObservedXY(void)
{
    Runtime_Lock();
    ImuXY_Begin(&xy, XY_OBSERVE, Board_Millis());
    Runtime_Unlock();
}

XYResult Attitude_ObservedXY(bool finish, uint32_t now, uint8_t mount, float yaw_offset)
{
    XYResult snapshot;
    float delta;
    Runtime_Lock();
    snapshot = ImuXY_Peek(&xy, XY_OBSERVE, now);
    delta = xy.yaw - xy.run[XY_OBSERVE].yaw;
    if (finish) xy.run[XY_OBSERVE].active = false;
    Runtime_Unlock();
    if (!strcmp(snapshot.status,"live")) {
        ChassisVector centre = Chassis_CenterDisplacement(snapshot.raw_x,snapshot.raw_y,
                                                          mount,yaw_offset,delta);
        snapshot.x = (int32_t)roundf(centre.x);
        snapshot.y = (int32_t)roundf(centre.y);
    }
    return snapshot;
}

/* 手动惯性测量独占一个积分器，不改变定距对照、静置自检或电机控制。 */
XYResult Attitude_ManualXY(bool begin, bool finish)
{
    XYResult snapshot;
    uint32_t now;
    Runtime_Lock();
    now = Board_Millis();
    if (begin) {
        manual_result.status = NULL;
        ImuXY_Begin(&xy, XY_MANUAL, now);
    }
    if (!manual_result.status && finish) manual_result = ImuXY_End(&xy, XY_MANUAL, now);
    snapshot = manual_result.status ? manual_result : ImuXY_Peek(&xy, XY_MANUAL, now);
    Runtime_Unlock();
    return snapshot;
}

/* The control and bus tasks may interrupt the parser. Publish complete frames. */
static void publish(void)
{
    Runtime_Lock();
    if (!imu.valid_frames ||
        (heading.has_angle && imu.angle_ms - heading.angle_ms > IMU_CONTROL_AGE_MS) ||
        (heading.has_gyro && imu.gyro_ms - heading.gyro_ms > IMU_CONTROL_AGE_MS))
        ++heading.generation;
    heading.has_angle = imu.angle_frames != 0;
    heading.has_gyro = imu.gyro_frames != 0;
    heading.yaw = imu.angle_deg[2];
    heading.phase = imu.yaw_unwrapped_deg;
    heading.rate = imu.gyro_dps[2];
    heading.angle_ms = imu.angle_ms;
    heading.gyro_ms = imu.gyro_ms;
    Runtime_Unlock();
}

HeadingSample Attitude_Heading(void)
{
    HeadingSample snapshot;
    Runtime_Lock();
    snapshot = heading;
    Runtime_Unlock();
    return snapshot;
}

bool Attitude_Read(JY901S *sample)
{
    bool on;
    Runtime_Lock();
    on = enabled;
    *sample = imu;
    Runtime_Unlock();
    return on;
}

static void interrupt_probe(void)
{
    if (!probe.running) return;
    probe.running = false;
    result.interrupted = true;
    probe_ready = true;
}

bool Attitude_Open(uint32_t baud)
{
    bool opened;
    Runtime_Lock();
    opened = Serial_Open(PORT_IMU, baud);
    if (opened) {
        interrupt_probe();
        JY901S_Init(&imu);
        memset(&xy, 0, sizeof(xy));
        motion.valid = false;
        manual_result.status = NULL;
        publish();
        enabled = true;
    }
    Runtime_Unlock();
    return opened;
}

bool Attitude_StartProbe(void)
{
    bool ready;
    uint32_t now;
    Runtime_Lock();
    now = Board_Millis();
    ready = Heading_Fresh(&heading, now);
    if (ready) {
        memset(&probe, 0, sizeof(probe));
        probe.running = true;
        ImuXY_Begin(&xy, XY_STILL, now);
        probe.start_ms = now;
        probe.origin = imu.yaw_unwrapped_deg;
        probe.peak_rate = fabsf(imu.gyro_dps[2]);
        probe.angles = imu.angle_frames;
        probe.gyros = imu.gyro_frames;
        probe.bad = imu.checksum_errors;
    }
    Runtime_Unlock();
    return ready;
}

bool Attitude_TakeProbe(ProbeResult *out)
{
    bool ready;
    Runtime_Lock();
    ready = probe_ready;
    if (ready) {
        *out = result;
        probe_ready = false;
    }
    Runtime_Unlock();
    return ready;
}

static void poll_probe(uint32_t now)
{
    float yaw, rate;
    if (!probe.running) return;
    if (!Heading_Fresh(&heading, now)) {
        interrupt_probe();
        return;
    }
    yaw = imu.yaw_unwrapped_deg - probe.origin;
    rate = fabsf(imu.gyro_dps[2]);
    if (yaw < probe.low) probe.low = yaw;
    if (yaw > probe.high) probe.high = yaw;
    if (rate > probe.peak_rate) probe.peak_rate = rate;
    if (now - probe.start_ms < 5000U) return;
    probe.running = false;
    result.interrupted = false;
    result.drift_md = (int32_t)(yaw * 1000.0f);
    result.span_md = (uint32_t)((probe.high - probe.low) * 1000.0f);
    result.peak_mdps = (uint32_t)(probe.peak_rate * 1000.0f);
    result.angles = imu.angle_frames - probe.angles;
    result.gyros = imu.gyro_frames - probe.gyros;
    result.bad = imu.checksum_errors - probe.bad;
    result.xy = ImuXY_End(&xy, XY_STILL, now);
    probe_ready = true;
}

void Attitude_Poll(uint32_t now)
{
    uint8_t byte;
    unsigned budget = 256U;
    if (!enabled) return;
    if (Serial_RxFault(PORT_IMU)) {
        interrupt_probe();
        JY901S_Init(&imu);
        memset(&xy, 0, sizeof(xy));
        motion.valid = false;
        manual_result.status = NULL;
        publish();
    }
    while (budget-- && Serial_Read(PORT_IMU, &byte)) {
        uint8_t type = JY901S_Feed(&imu, byte, now);
        if (type == 0x52U || type == 0x53U) publish();
        if (type == 0x53U) {
            XYResult raw;
            ImuXY_Update(&xy, &imu);
            raw = ImuXY_Peek(&xy, XY_MOVE, now);
            Runtime_Lock();
            motion.valid = !strcmp(raw.status,"live");
            motion.stamp = xy.last;
            motion.x = raw.raw_x;
            motion.y = raw.raw_y;
            Runtime_Unlock();
            if (xy.run[XY_MANUAL].active && xy.last - xy.run[XY_MANUAL].start >= 7500U)
                manual_result = ImuXY_End(&xy, XY_MANUAL, now);
        }
    }
    poll_probe(now);
}
