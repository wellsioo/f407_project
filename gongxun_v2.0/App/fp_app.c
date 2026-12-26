#include "fp_app.h"
#include "fp_session.h"
#include "fp_drive.h"
#include "fp_arm.h"
#include "console.h"
#include "runtime.h"
#include "attitude.h"
#include "motor_bus.h"
#include "servo_pwm.h"
#include "scoreboard.h"
#include "board.h"
#include "robot_config.h"
#include <string.h>

#define FP_HOST_LINK_MS 900U

typedef enum { IDLE, LISTEN, WAIT, PREP, RUN, FOLD, DONE, FAULT } Stage;
static const char *const stages[] = {"idle","listen","wait","prep","run","fold","done","fault"};

/* debug 只提交请求、读取快照。mission 独占 UART5、运动命令和状态机。 */
typedef struct {
    Stage stage;
    FpFrame frame;
    FpDriveState pose;
    uint32_t rx, tx, age, ticket, hash;
    bool host_ready;
    uint32_t uart_rx, uart_error, uart_drop;
    uint16_t drive_check_rpm;
    uint8_t step, arm, picked, placed, drive_check;
    const char *error;
} Snapshot;
static struct {
    bool active, pending, cancel, finish, listen, drive_check, changed, can_finish;
    uint16_t x,y,yaw;
    uint32_t ticket, hash, host_at;
    bool host_ready, go, running;
    RaceConfig cfg;
    Snapshot latest;
} request;
static struct {
    FpSession session;
    FpParser parser;
    PortStats uart_start;
    Snapshot status;
    uint32_t started, sent, received, reported, last_idle;
    bool idle_seen, initialized;
} app;
static uint16_t tx_seq;

bool FpApp_Busy(void)
{
    bool active;
    Runtime_Lock();
    active = request.active;
    Runtime_Unlock();
    return active;
}

static bool start(const RaceConfig *cfg, uint16_t x, uint16_t y, uint16_t yaw,
                  bool listen, uint16_t drive_check_rpm)
{
    bool drive_check = drive_check_rpm != 0;
    if (FpApp_Busy() || !MotorBus_Idle() || (drive_check ? Servo_TimedBusy() : Servo_Busy())) return false;
    request.cfg = *cfg;
    request.hash = RaceConfig_Hash(cfg);
    if (drive_check) request.cfg.travel_rpm = drive_check_rpm;
    request.x = x;
    request.y = y;
    request.yaw = yaw;
    request.listen = listen;
    request.drive_check = drive_check;
    Runtime_Lock();
    request.active = request.pending = true;
    request.cancel = request.finish = request.can_finish = false;
    request.host_ready = request.go = request.running = false;
    if (++request.ticket == 0) ++request.ticket;
    Runtime_Unlock();
    return true;
}

bool FpApp_Start(const RaceConfig *cfg, uint16_t x, uint16_t y, uint16_t yaw, bool listen)
{
    return start(cfg, x, y, yaw, listen, 0);
}

bool FpApp_StartDriveCheck(const RaceConfig *cfg, uint16_t x, uint16_t y, uint16_t yaw, uint16_t rpm)
{
    if (rpm < FP_DRIVE_CHECK_MIN_RPM || rpm > CHASSIS_MAX_RPM) return false;
    return start(cfg, x, y, yaw, false, rpm);
}

bool FpApp_Abort(void)
{
    bool active, owns_bus;
    Runtime_Lock();
    active = request.active;
    owns_bus = active && !request.listen;
    if (active) request.cancel = true;
    Runtime_Unlock();
    if (owns_bus) MotorBus_Abort();
    return active;
}

bool FpApp_Go(uint32_t ticket)
{
    bool ok;
    Runtime_Lock();
    ok = request.active && request.host_ready && !request.cancel && ticket==request.ticket;
    if (ok) {
        request.host_ready = false;
        request.go = true;
        request.host_at = Board_Millis();
    }
    Runtime_Unlock();
    return ok;
}

bool FpApp_Beat(uint32_t ticket)
{
    bool ok;
    uint32_t now = Board_Millis();
    Runtime_Lock();
    ok = request.active && request.running && !request.cancel && ticket==request.ticket &&
         now-request.host_at<FP_HOST_LINK_MS;
    if (ok) request.host_at = now;
    Runtime_Unlock();
    return ok;
}

bool FpApp_Finish(void)
{
    bool ok;
    Runtime_Lock();
    ok = request.active && request.can_finish;
    if (ok) request.finish = true;
    Runtime_Unlock();
    return ok;
}

void FpApp_Report(bool force)
{
    Snapshot s;
    bool send;
    Runtime_Lock();
    send = request.changed || force;
    s = request.latest;
    request.changed = false;
    Runtime_Unlock();
    if (!send) return;
    Console_Print("FP state=%s rx=%lu tx=%lu type=%u seq=%u permit=%u age=%lu "
                  "x=%u y=%u yaw=%u valid=%u busy=%u step=%u arm=%u pick=%u put=%u "
                  "a=%u b=%u c=%u error=%s drivecheck=%u test_rpm=%u uart_rx=%lu uart_err=%lu uart_drop=%lu ready=%u hash=%lu ticket=%lu\r\n",
                  stages[s.stage], (unsigned long)s.rx, (unsigned long)s.tx,
                  (unsigned)s.frame.type, (unsigned)s.frame.seq, (unsigned)s.frame.flags,
                  (unsigned long)s.age, (unsigned)s.pose.x, (unsigned)s.pose.y, (unsigned)s.pose.yaw,
                  (unsigned)s.pose.valid, (unsigned)s.pose.busy, (unsigned)s.step, (unsigned)s.arm,
                  (unsigned)s.picked, (unsigned)s.placed, (unsigned)s.frame.a,
                  (unsigned)s.frame.b, (unsigned)s.frame.c, s.error ? s.error : "-", (unsigned)s.drive_check,
                  (unsigned)s.drive_check_rpm, (unsigned long)s.uart_rx,
                  (unsigned long)s.uart_error, (unsigned long)s.uart_drop, (unsigned)s.host_ready,
                  (unsigned long)s.hash,(unsigned long)s.ticket);
}

static bool transmit(uint32_t now)
{
    uint8_t data[FP_WIRE_SIZE * 2U];
    FpDriveState p = app.status.pose;
    FpFrame out;
    FpSession_Pose(&out, tx_seq++, p.x, p.y, p.yaw, p.valid && app.status.stage == RUN);
    FpWire_Encode(&out, data);
    FpSession_Status(&app.session, &out, tx_seq++, p.busy);
    if (request.drive_check) {
        out.flags |= 16U;
        out.c = request.yaw;
    }
    FpWire_Encode(&out, data + FP_WIRE_SIZE);
    if (!Serial_Write(PORT_PI, data, sizeof(data))) return false;
    app.status.tx += 2;
    app.sent = now;
    return true;
}

static void stop(const char *reason)
{
    if (app.status.stage == PREP || app.status.stage == RUN || app.status.stage == FOLD) {
        MotorBus_Abort();
        if (!request.drive_check) {
            FpArm_Cancel();
            Servo_LockAll();
            Screen_Cancel();
        }
    }
    if (reason) FpSession_Fail(&app.session, reason);
    app.session.enabled = false;
    app.status.pose.valid = false;
    app.status.stage = reason ? FAULT : IDLE;
}

static void begin(uint32_t now)
{
    uint8_t old;
    memset(&app, 0, sizeof(app));
    FpSession_Init(&app.session, now);
    app.started = now;
    app.status.ticket = request.ticket;
    app.status.hash = request.hash;
    app.sent = now - 50U;
    app.reported = now - 250U;
    app.status.stage = request.listen ? LISTEN : WAIT;
    app.status.drive_check = request.drive_check;
    if (request.drive_check) app.status.drive_check_rpm = (uint16_t)request.cfg.travel_rpm;
    if (!Serial_Open(PORT_PI, 115200)) { stop("ports"); return; }
    (void)Serial_RxFault(PORT_PI);
    while (Serial_Read(PORT_PI, &old)) {}
    app.uart_start = Serial_Stats(PORT_PI);
    app.initialized = true;
    if (!request.listen && !Attitude_Open((uint32_t)request.cfg.imu_baud)) stop("ports");
}

static void receive(uint32_t now)
{
    unsigned budget = 128;
    uint8_t ch;
    FpFrame frame;
    if (Serial_RxFault(PORT_PI)) { stop("fp_uart"); return; }
    while (budget-- && Serial_Read(PORT_PI, &ch)) {
        FpEvent event;
        if (!FpWire_Feed(&app.parser, ch, &frame) || frame.type < 2 || frame.type > 4) continue;
        app.status.frame = frame;
        app.received = now;
        ++app.status.rx;
        if (request.drive_check && frame.type == 4) { stop("fp_test_arm"); return; }
        event = FpSession_Input(&app.session, &frame, now, app.status.pose.busy);
        if (event == FP_ABORT) { stop(app.session.error); return; }
        if (app.status.stage == WAIT || app.status.stage == PREP) {
            if (frame.type == 3 && frame.flags == 0 && app.session.last_seq == frame.seq) {
                app.last_idle = app.session.last_ms;
                app.idle_seen = true;
            }
            if (frame.type != 2 && frame.flags) { stop("fp_peer_active"); return; }
        }
        if (app.status.stage != RUN) continue;
        if (event == FP_STOP) FpDrive_Stop();
        if (event == FP_DRIVE) {
            if (frame.a < 252 || frame.a > 2148 || frame.b < 252 || frame.b > 2148 ||
                (request.drive_check && frame.c != request.yaw) ||
                !FpDrive_Target(frame.a,frame.b,frame.c,now)) { stop("fp_target"); return; }
        }
        if (event == FP_ARM && !FpArm_Start(frame.c & 255U, frame.c >> 8,
                                           frame.b & 255U, frame.b >> 8, now)) {
            stop("fp_arm");
            return;
        }
    }
}

/* 上位机启动只消费一次请求，并再次确认 FP3 停帧和 IMU 尚有效。 */
static void wait_host(uint32_t now)
{
    HeadingSample h = Attitude_Heading();
    bool ready = app.idle_seen && now-app.last_idle<240U && Heading_Fresh(&h,now);
    bool go;
    Runtime_Lock();
    go = request.go && !request.cancel && ready && now-request.host_at<FP_HOST_LINK_MS;
    request.go = false;
    request.host_ready = ready && !go && !request.cancel;
    request.running = go;
    app.status.host_ready = request.host_ready;
    Runtime_Unlock();
    if (!go) return;
    app.started = now;
    app.status.stage = PREP;
    if (request.drive_check) {
        if (!MotorBus_CheckStopped(now)) stop("wheel_not_stopped");
        return;
    }
    if (!FpArm_Prepare(&request.cfg, now)) { stop("arm_config"); return; }
    /* FP 不带任务码，屏幕只显示占位符与真实已完成计数。 */
    Screen_BlindWrite(&request.cfg, NULL, 0, 0);
}

static bool may_finish(uint32_t now)
{
    return !request.drive_check && app.status.stage == RUN && app.session.action.a == 36 && app.session.arm_state == 2 &&
           !app.status.pose.busy && app.status.frame.type == 3 && !app.status.frame.flags &&
           now - app.session.last_ms < 240U && MotorBus_Idle();
}

static void work(uint32_t now, bool finish)
{
    Stage phase = app.status.stage;
    if (phase == PREP && now - app.last_idle >= 300U) { stop("fp_lost"); return; }
    if (phase == RUN) {
        FpSession_Tick(&app.session, now);
        if (app.session.error) { stop(app.session.error); return; }
        FpDrive_Poll(now);
        app.status.pose = FpDrive_Read();
        if (!app.status.pose.valid) { stop(app.status.pose.error ? app.status.pose.error : "imu_stale"); return; }
        if (finish && may_finish(now)) {
            app.session.enabled = false;
            app.status.stage = FOLD;
            if (!FpArm_RetractRadar(now)) stop("fp_arm");
            return;
        }
    }
    if (request.drive_check) {
        if (phase == PREP) {
            MotorOutcome result;
            if (now - app.started > 1500U) { stop("wheel_not_stopped"); return; }
            if (!MotorBus_Result(&result)) return;
            if (!result.ok) { stop("wheel_not_stopped"); return; }
        }
    } else {
        FpArm_Poll(now);
        if (FpArm_Error()) { stop(FpArm_Error()); return; }
        if (FpArm_Busy()) return;
    }
    if (phase == PREP) {
        if (!FpDrive_Begin(&request.cfg, request.x, request.y, request.yaw, now)) {
            stop("imu_stale");
            return;
        }
        app.status.pose = FpDrive_Read();
        FpSession_Enable(&app.session, now);
        app.status.stage = RUN;
    } else if (phase == FOLD) {
        FpArm_Cancel();
        app.status.stage = DONE;
        app.status.pose.valid = false;
    } else if (app.session.arm_state == 1) {
        FpSession_ArmDone(&app.session, true);
        Screen_BlindWrite(&request.cfg, NULL, app.session.picked, app.session.placed);
    }
}

void FpApp_Poll(uint32_t now)
{
    bool pending, cancel, finish, terminal, host_lost;
    Stage before;
    Runtime_Lock();
    if (!request.active) { Runtime_Unlock(); return; }
    pending = request.pending;
    cancel = request.cancel;
    finish = request.finish;
    host_lost = request.running && now-request.host_at>=FP_HOST_LINK_MS;
    request.pending = request.finish = false;
    Runtime_Unlock();
    if (pending) begin(now);
    before = app.status.stage;
    if (cancel || (before == LISTEN && now - app.started >= 60000U)) stop(NULL);
    else if (before == PREP || before == RUN || before == FOLD) {
        if (host_lost) stop("host_lost");
        else if (now - app.started >= (uint32_t)request.cfg.round_ms) stop("round_timeout");
    }
    if (app.status.stage >= LISTEN && app.status.stage <= FOLD) receive(now);
    if (app.status.stage == WAIT) wait_host(now);
    else {
        app.status.host_ready = false;
        if (app.status.stage >= PREP && app.status.stage <= FOLD) work(now,finish);
    }
    if (app.initialized && (before != app.status.stage || now - app.sent >= 50U)) {
        if (!transmit(now)) stop("fp_tx");
    }
    terminal = app.status.stage == IDLE || app.status.stage == DONE || app.status.stage == FAULT;
    if (terminal || before != app.status.stage || now - app.reported >= 250U) {
        if (app.initialized) {
            PortStats uart = Serial_Stats(PORT_PI);
            app.status.uart_rx = uart.rx_bytes - app.uart_start.rx_bytes;
            app.status.uart_error = uart.rx_errors - app.uart_start.rx_errors;
            app.status.uart_drop = uart.rx_dropped - app.uart_start.rx_dropped;
        }
        app.status.age = !app.status.rx || now - app.received > 65535U ? 65535U : now - app.received;
        app.status.step = (uint8_t)app.session.action.a;
        app.status.arm = app.session.arm_state;
        app.status.picked = app.session.picked;
        app.status.placed = app.session.placed;
        app.status.error = app.session.error;
        app.reported = now;
        Runtime_Lock();
        request.latest = app.status;
        request.changed = true;
        request.can_finish = may_finish(now);
        if (terminal) request.active = request.running = request.host_ready = false;
        Runtime_Unlock();
    }
}
