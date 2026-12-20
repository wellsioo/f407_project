#include "race_io.h"
#include "arm.h"
#include "motor_bus.h"
#include "axis_pack.h"
#include "attitude.h"
#include "pi_link.h"
#include "scoreboard.h"
#include "servo_pwm.h"
#include "board.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

bool RaceIo_OpenMode(const RaceConfig *c, bool blind, uint32_t now)
{
    if (!MotorBus_Idle() || Servo_TimedBusy()) return false;
    if (blind) return true;
    return Attitude_Open((uint32_t)c->imu_baud) && PiLink_Open((uint32_t)c->pi_baud, now) &&
           (!c->screen_port || Screen_Start(c, NULL, 0, 0, true, now));
}

bool RaceIo_Open(const RaceConfig *c, uint32_t now)
{
    return RaceIo_OpenMode(c, false, now);
}

bool RaceIo_ReadyMode(bool blind, uint32_t now)
{
    if (blind) return MotorBus_Idle();
    {
        HeadingSample h = Attitude_Heading();
        return Heading_Fresh(&h, now) && PiLink_Alive(now) && MotorBus_Idle();
    }
}

bool RaceIo_Ready(uint32_t now)
{
    return RaceIo_ReadyMode(false, now);
}

void RaceIo_StartMode(RaceIo *io, const RaceConfig *c, bool blind)
{
    unsigned i;
    memset(io, 0, sizeof(*io));
    io->blind = blind;
    if (!blind) io->initial = Attitude_Heading();
    MotorBus_SetTolerant(c->tolerant_mode != 0);
    Servo_LockAll();
    if (!c->chassis_only || blind) {
        for (i = 0; i < SERVO_ROLES; ++i) {
            const ServoLimit *limit = &c->servo[i];
            if (limit->port) Servo_Configure((PwmPort)(limit->port-1),
                (uint16_t)limit->low, (uint16_t)limit->high);
        }
    }
}

void RaceIo_Start(RaceIo *io, const RaceConfig *c)
{
    RaceIo_StartMode(io, c, false);
}

void RaceIo_Stop(void)
{
    MotorBus_SetTolerant(false);
    PiLink_Cancel();
    MotorBus_Stop();
    /* 故障时不能自行松爪或切断重力轴。保留最后的 PWM，禁止发新目标。 */
    Servo_LockAll();
}

static bool submit_arm(const RaceConfig *c, const Action *a, uint32_t now)
{
    const AxisLimit *limit = &c->axis[a->channel];
    ArmRequest req = {.action = ARM_READ};
    req.id = axis_id[WHEEL_COUNT + a->channel];
    req.action = a->type == MOVE_AXIS ? ARM_TARGET : ARM_READ;
    req.rpm = (uint16_t)limit->rpm;
    req.expected_ppr = (uint32_t)limit->ppr;
    req.target = a->value;
    req.lower = limit->min;
    req.upper = limit->max;
    req.accel = (uint8_t)c->arm_accel;
    req.read_retries = c->tolerant_mode ? 2U : 0U;
    return MotorBus_Arm(&req, now);
}

/* 自动与台架定距共用换算。只有实车比赛绑定出发航向与姿态代次。 */
void RaceIo_Travel(const RaceConfig *c, TravelCalibration *t)
{
    memset(t, 0, sizeof(*t));
    t->geometry.diameter_mm = c->diameter_um * 0.001f;
    t->geometry.track_mm = c->track_um * 0.001f;
    t->geometry.wheelbase_mm = c->base_um * 0.001f;
    t->geometry.motor_per_wheel = c->ratio_milli * 0.001f;
    t->ramp = (float)c->ramp;
    t->brake = (float)c->brake;
}

static bool submit_drive(const RaceIo *io, const Race *race, const Action *a, uint32_t now)
{
    const RaceConfig *c = race->cfg;
    FieldPoint end = a->end;
    DriveGoal goal = {.mode = DRIVE_MOVE};
    DriveSettings settings = {.polarity = {0}};
    TravelCalibration *t = &settings.travel;
    int32_t x = end.x - race->position.x, y = end.y - race->position.y;
    unsigned i;
    uint16_t drive_yaw = (uint16_t)c->yaw_limit;
    if (c->tolerant_mode && drive_yaw * 2U < 8U) drive_yaw = 8U;
    else if (c->tolerant_mode) drive_yaw = (uint16_t)(drive_yaw * 2U);
    if ((!x && !y) || (x && y)) return false;
    /* 只补本段行进方向的误差。若补偿会掉头或短于底盘可控距离，停车复核。 */
    if (x) {
        int32_t corrected = x + io->remainder.x;
        if (x > 0 ? corrected < 10 : corrected > -10) return false;
        x = corrected;
    } else {
        int32_t corrected = y + io->remainder.y;
        if (y > 0 ? corrected < 10 : corrected > -10) return false;
        y = corrected;
    }
    goal.direction = x ? (x > 0 ? FORWARD : BACKWARD) : (y > 0 ? LEFT : RIGHT);
    goal.distance_mm = (uint16_t)(labs(x) + labs(y));
    goal.mode = DRIVE_MOVE;
    goal.rpm = (uint16_t)c->travel_rpm;
    goal.lock = true;
    for (i = 0; i < WHEEL_COUNT; ++i) settings.polarity[i] = (int8_t)c->motor_sign[i];
    settings.strafe_scale = c->strafe_pct * 0.01f;
    settings.lock.kp = c->kp100 * 0.01f;
    settings.lock.kd = c->kd100 * 0.01f;
    RaceIo_Travel(c, t);
    t->heading = io->initial.phase;
    t->generation = io->initial.generation;
    t->yaw_limit = drive_yaw;
    t->transit = a->transit;
    t->settle_ms = (uint16_t)(a->transit ? c->corner_ms : 200);
    return MotorBus_Drive(&goal, &settings, now);
}

static bool needs_tray_wait(const RaceIo *io, const RaceConfig *c, const Action *a, uint32_t now)
{
    if (!io->tray_ready_at || (int32_t)(io->tray_ready_at - now) <= 0) return false;
    if (a->type == CHECK_SLOT) return true;
    if (a->type == MOVE_AXIS && a->channel == ARM_LIFT &&
        a->where.place == ONBOARD && a->value != c->safe_lift) return true;
    return false;
}

static bool issue(RaceIo *io, Race *r, const RaceOrder *order, uint32_t now)
{
    const Action *a = &order->action;
    io->ticket = order->ticket;
    io->started = now;
    io->checking_stop = false;
    switch (a->type) {
    case READ_AXIS:
        if (!io->wheels_checked && !io->blind) {
            io->checking_stop = true;
            return MotorBus_CheckStopped(now);
        }
        return submit_arm(r->cfg, a, now);
    case MOVE_AXIS:
        return submit_arm(r->cfg, a, now);
    case DRIVE_LINE:
        return submit_drive(io, r, a, now);
    case COMMIT_ONLY:
        return true;
    case UPDATE_DISPLAY:
        if (!r->cfg->screen_port) return PiLink_Request(r, now);
        return Screen_StartMode(r->cfg, r->match.code, r->match.actual.picked,
                                r->match.actual.placed, false, r->cfg->tolerant_mode != 0, now);
    case SET_SERVO:
        if (!Servo_Hold((PwmPort)(r->cfg->servo[a->channel].port-1), (uint16_t)a->value))
            return false;
        if (a->channel == TRAY && r->cfg->overlap_servo)
            io->tray_ready_at = now + (uint32_t)r->cfg->servo[TRAY].wait_ms;
        return true;
    default:
        return PiLink_Request(r, now);
    }
}

static const char *check_start_pose(const RaceConfig *c, unsigned axis, const ArmReport *arm)
{
    int32_t start = axis == ARM_LIFT ? c->safe_lift :
                    axis == ARM_ROTATE ? c->folded_rotate : c->folded_reach;
    if (!(arm->valid & 1U)) return "need_zero";
    if (Arm_Health(&arm->sample) != ARM_OK || arm->sample.rpm != 0 ||
        (arm->sample.options & 0x86U) != 6U || arm->sample.response != 1U ||
        arm->sample.microsteps != 16 || arm->sample.ppr != (uint32_t)c->axis[axis].ppr)
        return "arm_config";
    if (!RaceConfig_InRange(c, (ArmAxis)axis, arm->relative) ||
        labs(arm->relative - start) > c->start_tolerance) return "not_folded";
    return NULL;
}

static const char *motor_fault(const MotorOutcome *out)
{
    if (out->reason == MOTOR_ENCODER_LOST) return "wheel_feedback";
    if (out->reason == MOTOR_NAV_STALE) return "imu_stale";
    if (out->reason == MOTOR_NAV_DEVIATION) return "yaw";
    if (out->reason != MOTOR_ARM) return "drive_feedback";
    switch (out->arm.error) {
    case ARM_LIMIT:
    case ARM_RANGE: return "axis_range";
    case ARM_CHANGED:
    case ARM_UNREFERENCED: return "need_zero";
    case ARM_STALLED: return "axis_stall";
    case ARM_ACK: return "axis_ack";
    case ARM_OFFLINE: return "axis_offline";
    case ARM_SPEED: return "axis_speed";
    default: return "axis_fault";
    }
}

/* 已停稳后才使用横向读数。行驶中四轮分时采样会造成瞬时的假横移。
 * 无外部绝对定位时，这里只能约束编码器可观测的误差，无法检测四轮一起打滑。 */
static const char *check_arrival(RaceIo *io, Race *r, FieldPoint end,
                                 const MotorOutcome *out)
{
    int32_t dx = end.x - r->position.x, dy = end.y - r->position.y;
    int32_t limit = r->cfg->arrival_mm;
    int32_t hard = r->cfg->tolerant_mode ? (limit * 3 > 45 ? limit * 3 : 45) : limit;
    if (labs(out->error_mm) > hard) return "distance";
    if (labs(out->cross_mm) > hard) return "cross_track";
    if (dx) {
        io->remainder.x = dx > 0 ? out->error_mm : -out->error_mm;
        io->remainder.y -= out->cross_mm;
    } else {
        io->remainder.y = dy > 0 ? out->error_mm : -out->error_mm;
        io->remainder.x -= out->cross_mm;
    }
    if (labs(io->remainder.x) > hard || labs(io->remainder.y) > hard)
        return "cross_track";
    if (r->cfg->tolerant_mode &&
        (labs(out->error_mm) > limit || labs(out->cross_mm) > limit ||
         labs(io->remainder.x) > limit || labs(io->remainder.y) > limit)) {
        Race_NoteWarning(r, "arrival_tol");
    }
    return NULL;
}

static bool motor_complete(RaceIo *io, Race *r, const Action *a, RaceReply *reply, uint32_t now)
{
    MotorOutcome out;
    MotorBus_Keep(now);
    if (!MotorBus_Result(&out)) return false;
    if (!out.ok) {
        reply->error = io->checking_stop ? "wheel_not_stopped" : motor_fault(&out);
        return true;
    }
    if (io->checking_stop) {
        io->checking_stop = false;
        io->wheels_checked = true;
        if (a->type == READ_AXIS) {
            if (submit_arm(r->cfg, a, now)) return false;
            reply->error = "arm_busy";
        }
    } else if (a->type == DRIVE_LINE) {
        /* 停车帧发完后还要核对四个速度。不能靠等固定时间确认停稳。 */
        reply->error = check_arrival(io, r, a->end, &out);
        if (reply->error) return true;
        if (MotorBus_CheckStopped(now)) {
            io->checking_stop = true;
            return false;
        } else reply->error = "drive_busy";
    } else if (a->type == READ_AXIS) {
        reply->error = check_start_pose(r->cfg, a->channel, &out.arm);
    }
    return true;
}

void RaceIo_Poll(RaceIo *io, Race *r, uint32_t now)
{
    const RaceOrder *order;
    const Action *a;
    RaceReply reply = {0};
    if (!io->blind) {
        HeadingSample h = Attitude_Heading();
        float yaw_lim = (float)r->cfg->yaw_limit;
        if (r->cfg->tolerant_mode) {
            bool driving_now = r->pending && r->order.action.type == DRIVE_LINE;
            if (driving_now) yaw_lim = yaw_lim * 2.0f > 8.0f ? yaw_lim * 2.0f : 8.0f;
            else yaw_lim = yaw_lim * 3.0f > 12.0f ? yaw_lim * 3.0f : 12.0f;
        }
        if (!PiLink_Alive(now)) Race_Fail(r, "pi_lost");
        if (!Heading_Fresh(&h, now) || h.generation != io->initial.generation)
            Race_Fail(r, "imu_stale");
        if (fabsf(Chassis_Wrap(h.phase - io->initial.phase)) > yaw_lim)
            Race_Fail(r, "yaw");
    }
    order = Race_Next(r, now);
    if (!order) return;
    if (io->ticket != order->ticket) {
        if (needs_tray_wait(io, r->cfg, &order->action, now)) {
            io->waiting_tray = true;
            return;
        }
        io->waiting_tray = false;
        if (!io->blind) PiLink_Cancel();
        if (!issue(io, r, order, now)) {
            if (r->cfg->tolerant_mode && order->action.type == UPDATE_DISPLAY) {
                reply.ticket = order->ticket;
                reply.error = "screen_tx";
                Race_Reply(r, &reply, now);
                return;
            }
            Race_Fail(r, "dispatch");
        }
        return;
    }
    a = &order->action;
    reply.ticket = order->ticket;
    switch (a->type) {
    case SET_SERVO:
        if (a->channel == TRAY && r->cfg->overlap_servo) break;
        if (now - io->started < (uint32_t)r->cfg->servo[a->channel].wait_ms) return;
        break;
    case COMMIT_ONLY:
        if (now - io->started < 50U) return;
        break;
    case READ_AXIS:
    case MOVE_AXIS:
    case DRIVE_LINE:
        if (!motor_complete(io, r, a, &reply, now)) return;
        break;
    case UPDATE_DISPLAY:
        if (!r->cfg->screen_port) {
            if (!PiLink_Reply(&reply)) return;
        } else {
            ScreenState state = Screen_Poll(now);
            if (state == SCREEN_WAIT) return;
            if (state != SCREEN_VERIFIED) {
                if (r->cfg->tolerant_mode)
                    Screen_BlindWrite(r->cfg, r->match.code,
                                      r->match.actual.picked, r->match.actual.placed);
                reply.error = Screen_Error();
            }
        }
        break;
    default:
        if (!PiLink_Reply(&reply)) return;
        break;
    }
    Race_Reply(r, &reply, now);
}
