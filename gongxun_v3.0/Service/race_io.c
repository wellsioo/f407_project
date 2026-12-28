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

bool RaceIo_OpenMode(const RaceConfig *c, RaceIoMode mode, uint32_t now)
{
    if (!MotorBus_Idle() || Servo_TimedBusy()) return false;
    if (mode == RACE_IO_BLIND) return true;
    if (!Attitude_Open((uint32_t)c->imu_baud)) return false;
    if (mode == RACE_IO_CHASSIS) return true;
    if (!PiLink_Open((uint32_t)c->pi_baud, now)) return false;
    if (c->screen_port && !Screen_Start(c, NULL, 0, 0, true, now) && !c->tolerant_mode)
        return false;
    return true;
}

bool RaceIo_Open(const RaceConfig *c, uint32_t now)
{
    return RaceIo_OpenMode(c, RACE_IO_FULL, now);
}

bool RaceIo_ReadyMode(RaceIoMode mode, uint32_t now)
{
    if (mode == RACE_IO_BLIND) return MotorBus_Idle();
    {
        HeadingSample h = Attitude_Heading();
        return Heading_Fresh(&h, now) && MotorBus_Idle() &&
               (mode == RACE_IO_CHASSIS || PiLink_Alive(now));
    }
}

bool RaceIo_Ready(uint32_t now)
{
    return RaceIo_ReadyMode(RACE_IO_FULL, now);
}

void RaceIo_StartMode(RaceIo *io, const RaceConfig *c, RaceIoMode mode)
{
    unsigned i;
    memset(io, 0, sizeof(*io));
    io->mode = mode;
    if (mode == RACE_IO_FULL) io->source.mode = LOC_KALMAN;
    if (mode != RACE_IO_BLIND) io->initial = Attitude_Heading();
    MotorBus_SetTolerant(c->tolerant_mode != 0);
    if (mode == RACE_IO_CHASSIS) return;
    Servo_LockAll();
    if (!c->chassis_only || mode == RACE_IO_BLIND) {
        for (i = 0; i < SERVO_ROLES; ++i) {
            const ServoLimit *limit = &c->servo[i];
            if (limit->port) Servo_Configure((PwmPort)(limit->port-1),
                (uint16_t)limit->low, (uint16_t)limit->high);
        }
    }
}

void RaceIo_Start(RaceIo *io, const RaceConfig *c)
{
    RaceIo_StartMode(io, c, RACE_IO_FULL);
}

void RaceIo_Stop(void)
{
    MotorBus_SetTolerant(false);
    PiLink_Cancel();
    MotorBus_Stop();
    /* 故障时不能自行松爪或切断重力轴。保留最后的 PWM，禁止发新目标。 */
    Servo_LockAll();
}

static bool submit_arm(RaceIo *io, const RaceConfig *c, const Action *a, uint32_t now)
{
    const AxisLimit *limit = &c->axis[a->channel];
    ArmRequest req = {.action = ARM_READ};
    io->arm_collision = false;
    if (a->type == MOVE_AXIS &&
        (io->arm_known != 7U ||
         !RaceConfig_ArmSafeMove(c, (ArmAxis)a->channel, a->value, io->arm_pos))) {
        io->arm_collision = true;
        return false;
    }
    req.id = axis_id[WHEEL_COUNT + a->channel];
    req.action = a->type == MOVE_AXIS ? ARM_TARGET : ARM_READ;
    req.rpm = (uint16_t)limit->rpm;
    req.expected_ppr = (uint32_t)limit->ppr;
    req.target = a->value;
    req.lower = limit->min;
    req.upper = limit->max;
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

/* 只使用正交停靠姿态。车体向量转场地用正角，场地向量转车体用负角。 */
static FieldPoint rotate_vector(int32_t x, int32_t y, int deg)
{
    FieldPoint p = {x,y};
    if (deg == 90) { p.x = -y; p.y = x; }
    else if (deg == -90) { p.x = y; p.y = -x; }
    else if (deg == 180 || deg == -180) { p.x = -x; p.y = -y; }
    return p;
}

static FieldPoint current_position(const RaceIo *io, bool selected)
{
    FieldPoint position = selected ? io->control_position : io->encoder_position;
    if (io->drive_x || io->drive_y) {
        MotorNavigation nav = MotorBus_Navigation();
        if (nav.distance_valid) {
            int32_t along = selected ? nav.selected_along_mm : nav.distance_along_mm;
            int32_t cross = selected ? nav.selected_cross_mm : nav.distance_cross_mm;
            FieldPoint delta = rotate_vector(
                io->drive_x ? io->drive_x*along : cross,
                io->drive_y ? io->drive_y*along : cross,
                io->drive_heading);
            position.x += delta.x;
            position.y += delta.y;
        }
    }
    return position;
}

FieldPoint RaceIo_EncoderPosition(const RaceIo *io) { return current_position(io,false); }
FieldPoint RaceIo_ControlPosition(const RaceIo *io) { return current_position(io,true); }

const char *RaceIo_ImuPosition(const RaceIo *io, uint32_t now, bool finish, FieldPoint *position)
{
    *position = io->imu_position;
    if (!io->source.mount) return "off";
    if (io->imu_issue) return io->imu_issue;
    if (io->drive_x || io->drive_y) {
        XYResult sample = Attitude_ObservedXY(finish, now, io->source.mount, io->imu_yaw_offset);
        if (strcmp(sample.status,"live")) return sample.status;
        position->x += sample.x;
        position->y += sample.y;
    }
    return NULL;
}

static bool submit_turn(RaceIo *io, const Race *race, const Action *a, uint32_t now)
{
    const RaceConfig *c = race->cfg;
    DriveSettings settings = {.polarity = {0}};
    DriveGoal goal = {.mode = DRIVE_TURN};
    int delta = a->value - race->heading_deg;
    unsigned i;
    if (!race->offline_drive || !io->wheels_checked || !delta || abs(delta)>180) return false;
    goal.direction = delta > 0 ? CCW : CW;
    goal.degrees = (uint16_t)abs(delta);
    goal.rpm = io->test_rpm ? io->test_rpm : (uint16_t)c->travel_rpm;
    if (io->turn_rpm) goal.rpm = io->turn_rpm;
    else if (goal.rpm > DOCK_TURN_MAX_RPM) goal.rpm = DOCK_TURN_MAX_RPM;
    for (i=0; i<WHEEL_COUNT; ++i) settings.polarity[i] = (int8_t)c->motor_sign[i];
    settings.turn.kp = c->turn_kp100 * 0.01f;
    settings.turn.ki = c->turn_ki100 * 0.01f;
    settings.turn.kd = c->turn_kd100 * 0.01f;
    RaceIo_Travel(c,&settings.travel);
    settings.travel.heading = io->initial.phase + a->value;
    settings.travel.generation = io->initial.generation;
    settings.travel.yaw_limit = (uint16_t)c->yaw_limit;
    return MotorBus_Drive(&goal,&settings,now);
}

static bool submit_drive(RaceIo *io, const Race *race, const Action *a, uint32_t now)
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
    RaceIo_Travel(c, t);
    FieldPoint body = rotate_vector(x,y,-race->heading_deg);
    /* 航点模式保留上一段的两个轴误差，定距模式仍只补沿程误差。 */
    if (io->pose_control) {
        FieldPoint target = rotate_vector(end.x-io->control_position.x,
                                          end.y-io->control_position.y,-race->heading_deg);
        int32_t along = body.x ? target.x : target.y;
        int32_t cross = body.x ? target.y : target.x;
        if (labs(cross)>c->arrival_mm || labs(along)>5000) return false;
        /* 用目标的实际方向处理短段，允许主轴已到而另一轴还有余差。 */
        if (along) {
            if (body.x) body.x = along;
            else body.y = along;
        } else if (cross) {
            body = target;
            cross = 0;
        } else {
            /* 已在目标点，仍走停稳验证。1 mm 在停止死区内。 */
            body.x = 1;
            body.y = 0;
        }
        t->pose_control = true;
        t->cross_target_mm = (int16_t)cross;
        t->arrival_mm = (uint16_t)c->arrival_mm;
    } else {
        int32_t planned = x ? x : y;
        int32_t corrected = planned + (x ? io->remainder.x : io->remainder.y);
        if (planned > 0 ? corrected < 10 : corrected > -10) return false;
        body = rotate_vector(x ? corrected : 0,y ? corrected : 0,-race->heading_deg);
    }
    goal.direction = body.x ? (body.x > 0 ? FORWARD : BACKWARD) : (body.y > 0 ? LEFT : RIGHT);
    goal.distance_mm = (uint16_t)(labs(body.x) + labs(body.y));
    goal.mode = DRIVE_MOVE;
    goal.rpm = io->test_rpm ? io->test_rpm : (uint16_t)c->travel_rpm;
    goal.source = io->source;
    goal.lock = true;
    /* 四向转场都闭合垂直于路线的位移误差。前后行驶纠 Y，横移纠 X。 */
    goal.line_xy = true;
    for (i = 0; i < WHEEL_COUNT; ++i) settings.polarity[i] = (int8_t)c->motor_sign[i];
    settings.strafe_scale = c->strafe_pct * 0.01f;
    settings.lock.kp = c->kp100 * 0.01f;
    settings.lock.ki = c->ki100 * 0.01f;
    settings.lock.kd = c->kd100 * 0.01f;
    t->cautious_stop = io->mode == RACE_IO_CHASSIS;
    t->heading = io->initial.phase + race->heading_deg;
    t->generation = io->initial.generation;
    t->yaw_limit = drive_yaw;
    if (io->source.mount && !io->imu_issue) {
        HeadingSample heading = Attitude_Heading();
        io->imu_yaw_offset = Chassis_Wrap(heading.phase - io->initial.phase);
        Attitude_BeginObservedXY();
    }
    if (!MotorBus_Drive(&goal, &settings, now)) return false;
    io->drive_heading = race->heading_deg;
    io->drive_x = body.x > 0 ? 1 : body.x < 0 ? -1 : 0;
    io->drive_y = body.y > 0 ? 1 : body.y < 0 ? -1 : 0;
    return true;
}

/* 每次换向或长边分段都要重新建立静态偏置。等待时仍执行上位机续期和超时检查。 */
static bool begin_line(RaceIo *io, Race *r, const Action *a, uint32_t now)
{
    bool observe_xy = io->source.mount && !io->imu_issue;
    if (io->source.mode == LOC_IMU ||
        (observe_xy && (io->source.mode == LOC_ENCODER || !strcmp(Attitude_XYReady(),"rest")))) {
        io->waiting_xy = true;
        io->started = now;
        return true;
    }
    return submit_drive(io,r,a,now);
}

static bool issue(RaceIo *io, Race *r, const RaceOrder *order, uint32_t now)
{
    const Action *a = &order->action;
    io->ticket = order->ticket;
    io->started = now;
    io->checking_stop = false;
    switch (a->type) {
    case READ_AXIS:
        if (!io->wheels_checked && io->mode != RACE_IO_BLIND) {
            io->checking_stop = true;
            return MotorBus_CheckStopped(now);
        }
        return submit_arm(io, r->cfg, a, now);
    case MOVE_AXIS:
        return submit_arm(io, r->cfg, a, now);
    case TURN_TO:
        return submit_turn(io,r,a,now);
    case DRIVE_LINE:
        if (io->mode == RACE_IO_CHASSIS && !io->wheels_checked) {
            io->checking_stop = true;
            return MotorBus_CheckStopped(now);
        }
        return begin_line(io, r, a, now);
    case COMMIT_ONLY:
        return true;
    case UPDATE_DISPLAY:
        if (!r->cfg->screen_port) return PiLink_Request(r, now);
        return Screen_StartMode(r->cfg, r->match.code, r->match.actual.picked,
                                r->match.actual.placed, false, r->cfg->tolerant_mode != 0, now);
    case SET_SERVO:
        if (!Servo_Hold((PwmPort)(r->cfg->servo[a->channel].port-1), (uint16_t)a->value))
            return false;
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
        (arm->sample.options & 0x84U) != 4U || arm->sample.response != 1U ||
        arm->sample.microsteps != 16 || arm->sample.ppr != (uint32_t)c->axis[axis].ppr)
        return "arm_config";
    if (!RaceConfig_InRange(c, (ArmAxis)axis, arm->relative) ||
        labs(arm->relative - start) > c->start_tolerance) return "not_folded";
    return NULL;
}

static const char *motor_fault(const MotorOutcome *out)
{
    if (out->reason == MOTOR_STOP_TIMEOUT) return "wheel_not_stopped";
    if (out->reason == MOTOR_POSE_LOST) return "pose_lost";
    if (out->reason == MOTOR_XY_INVALID) return "xy_invalid";
    if (out->reason == MOTOR_XY_LIMIT) return "xy_limit";
    if (out->reason == MOTOR_XY_DISAGREE) return "xy_disagree";
    if (out->reason == MOTOR_ENCODER_LOST) return "wheel_feedback";
    if (out->reason == MOTOR_NAV_STALE) return "imu_stale";
    if (out->reason == MOTOR_NAV_DEVIATION) return "yaw";
    if (out->reason == MOTOR_TURN_REVERSED || out->reason == MOTOR_TURN_STALLED ||
        out->reason == MOTOR_TURN_TIMEOUT) return "turn_failed";
    if (out->reason != MOTOR_ARM) return "drive_feedback";
    switch (out->arm.error) {
    case ARM_LIMIT:
    case ARM_OVERSHOOT:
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

/* 到站校验用停车后的横偏，行驶控制用分时采样对齐后的横偏。
 * 无外部绝对定位时，这里只能约束编码器可观测的误差，无法检测四轮一起打滑。 */
static const char *check_arrival(RaceIo *io, Race *r, FieldPoint end,
                                 const MotorOutcome *out)
{
    int32_t dx = end.x - r->position.x;
    FieldPoint cross = rotate_vector(io->drive_y ? out->cross_mm : 0,
                                     io->drive_x ? out->cross_mm : 0,io->drive_heading);
    int32_t limit = r->cfg->arrival_mm;
    int32_t hard = r->cfg->tolerant_mode ? (limit * 3 > 45 ? limit * 3 : 45) : limit;
    if (io->pose_control) {
        int32_t ex = end.x-io->control_position.x, ey = end.y-io->control_position.y;
        if (labs(dx ? ex : ey)>limit) return "distance";
        if (labs(dx ? ey : ex)>limit) return "cross_track";
        return NULL;
    }
    if (labs(out->error_mm) > hard) return "distance";
    if (labs(out->cross_mm) > hard) return "cross_track";
    if (dx) {
        io->remainder.x = dx > 0 ? out->error_mm : -out->error_mm;
        io->remainder.y -= cross.y;
    } else {
        io->remainder.y = end.y > r->position.y ? out->error_mm : -out->error_mm;
        io->remainder.x -= cross.x;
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
    if (io->waiting_xy) {
        bool expired = now - io->started >= 3000U;
        bool required = io->source.mode == LOC_IMU;
        if (expired && required) {
            reply->error = "xy_rest";
            return true;
        }
        if (!expired) {
            const char *xy = Attitude_XYReady();
            /* 卡尔曼只在有加速度帧且正在静置时等待可选观测。 */
            if (io->source.mode == LOC_KALMAN ? !strcmp(xy,"rest") :
                (now - io->started < 800U || strcmp(xy,"ready"))) return false;
        }
        if (required && Attitude_BeginMoveXY()) return false;
        io->waiting_xy = false;
        if (submit_drive(io,r,a,now)) return false;
        reply->error = "drive_busy";
        return true;
    }
    MotorBus_Keep(now);
    if (!MotorBus_Result(&out)) return false;
    if (!out.ok) {
        reply->error = io->checking_stop ? "wheel_not_stopped" : motor_fault(&out);
        return true;
    }
    if (io->checking_stop) {
        bool first_drive = io->mode == RACE_IO_CHASSIS && a->type == DRIVE_LINE && !io->wheels_checked;
        io->checking_stop = false;
        io->wheels_checked = true;
        if (first_drive) {
            if (begin_line(io, r, a, now)) return false;
            reply->error = "drive_busy";
        } else if (a->type == READ_AXIS) {
            if (submit_arm(io, r->cfg, a, now)) return false;
            reply->error = io->arm_collision ? "arm_collision" : "arm_busy";
        }
    } else if (a->type == TURN_TO) {
        if (out.reason != MOTOR_TURN_DONE) reply->error = "turn_failed";
        else if (MotorBus_ConfirmDistanceStop(now)) {
            io->checking_stop = true;
            return false;
        } else reply->error = "drive_busy";
    } else if (a->type == DRIVE_LINE) {
        /* 运动层已核实连续零速和末位置，发出下一段前再核对驱动器状态。 */
        FieldPoint imu_position;
        io->imu_issue = RaceIo_ImuPosition(io, now, true, &imu_position);
        io->imu_position = imu_position;
        io->encoder_position = RaceIo_EncoderPosition(io);
        io->control_position = RaceIo_ControlPosition(io);
        reply->error = check_arrival(io, r, a->end, &out);
        io->drive_x = io->drive_y = 0;
        if (reply->error) return true;
        if (MotorBus_ConfirmDistanceStop(now)) {
            io->checking_stop = true;
            return false;
        } else reply->error = "drive_busy";
    } else if (a->type == READ_AXIS) {
        if (out.reason != MOTOR_ARM || out.arm.id != axis_id[WHEEL_COUNT + a->channel] ||
            out.arm.action != ARM_READ) reply->error = "axis_fault";
        else {
            reply->error = check_start_pose(r->cfg, a->channel, &out.arm);
            if (!reply->error) {
                io->arm_pos[a->channel] = out.arm.relative;
                io->arm_known |= (uint8_t)(1U << a->channel);
            }
        }
    } else if (a->type == MOVE_AXIS) {
        if (out.reason != MOTOR_ARM || out.arm.id != axis_id[WHEEL_COUNT + a->channel] ||
            out.arm.action != ARM_TARGET || !(out.arm.valid & 1U) ||
            out.arm.moving || out.arm.sample.rpm != 0 || !(out.arm.sample.flags & 2U) ||
            Arm_Health(&out.arm.sample) != ARM_OK) reply->error = "axis_fault";
        else if (out.arm.sample.ppr != (uint32_t)r->cfg->axis[a->channel].ppr)
            reply->error = "arm_config";
        else if (!RaceConfig_InRange(r->cfg, (ArmAxis)a->channel, out.arm.relative))
            reply->error = "axis_range";
        else {
            io->arm_pos[a->channel] = out.arm.relative;
            io->arm_known |= (uint8_t)(1U << a->channel);
        }
    }
    return true;
}

void RaceIo_Poll(RaceIo *io, Race *r, uint32_t now)
{
    const RaceOrder *order;
    const Action *a;
    RaceReply reply = {0};
    if (io->mode != RACE_IO_BLIND) {
        HeadingSample h = Attitude_Heading();
        float yaw_lim = (float)r->cfg->yaw_limit;
        if (r->cfg->tolerant_mode) {
            bool driving_now = r->pending && r->order.action.type == DRIVE_LINE;
            if (driving_now) yaw_lim = yaw_lim * 2.0f > 8.0f ? yaw_lim * 2.0f : 8.0f;
            else yaw_lim = yaw_lim * 3.0f > 12.0f ? yaw_lim * 3.0f : 12.0f;
        }
        if (io->mode == RACE_IO_FULL && !PiLink_Alive(now)) Race_Fail(r, "pi_lost");
        if (!Heading_Fresh(&h, now) || h.generation != io->initial.generation)
            Race_Fail(r, "imu_stale");
        bool turning = r->pending && r->order.action.type == TURN_TO;
        int reference = turning ? r->order.action.value : r->heading_deg;
        /* 转动中由定角控制器检查反转、停滞和超时。停车复查时必须已朝目标。 */
        if ((!turning || io->checking_stop) &&
            fabsf(Chassis_Wrap(h.phase - io->initial.phase - reference)) > yaw_lim)
            Race_Fail(r, "yaw");
    }
    order = Race_Next(r, now);
    if (!order) return;
    if (io->mode == RACE_IO_CHASSIS && order->action.type != DRIVE_LINE && order->action.type != TURN_TO) {
        Race_Fail(r, "dispatch");
        return;
    }
    if (io->ticket != order->ticket) {
        if (order->action.type == TURN_TO && (!Route_MapTurnClear(r->cfg,&r->map,io->encoder_position) ||
            (io->pose_control && !Route_MapTurnClear(r->cfg,&r->map,io->control_position)))) {
            Race_Fail(r,"turn_space");
            return;
        }
        if (io->mode == RACE_IO_FULL) PiLink_Cancel();
        if (!issue(io, r, order, now)) {
            if (r->cfg->tolerant_mode && order->action.type == UPDATE_DISPLAY) {
                reply.ticket = order->ticket;
                reply.error = "screen_tx";
                Race_Reply(r, &reply, now);
                return;
            }
            Race_Fail(r, io->arm_collision ? "arm_collision" : "dispatch");
        }
        return;
    }
    a = &order->action;
    reply.ticket = order->ticket;
    switch (a->type) {
    case SET_SERVO:
        if (now - io->started < (uint32_t)r->cfg->servo[a->channel].wait_ms) return;
        break;
    case COMMIT_ONLY:
        if (now - io->started < 50U) return;
        break;
    case READ_AXIS:
    case MOVE_AXIS:
    case DRIVE_LINE:
    case TURN_TO:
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
