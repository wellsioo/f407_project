#ifndef GX_MOTOR_BUS_H
#define GX_MOTOR_BUS_H
#include "drive.h"
#include "arm.h"
#include "zdt_xs.h"

typedef enum {
    MOTOR_REPLY,
    MOTOR_TIMEOUT,
    MOTOR_REJECTED,
    MOTOR_DRIVER_E2,
    MOTOR_DRIVER_EE,
    MOTOR_WHEELS_END,
    MOTOR_HEARTBEAT,
    MOTOR_CHECK_FAILED,
    MOTOR_TX,
    MOTOR_CFG_TX,
    MOTOR_CFG_INVALID,
    MOTOR_CFG_TIMEOUT,
    MOTOR_WHEEL,
    MOTOR_NAV_NEED,
    MOTOR_HOLD_NEED,
    MOTOR_LATE,
    MOTOR_INVALID_FRAME,
    MOTOR_MANUAL_ACTIVE,
    MOTOR_DRIVE_QUEUED,
    MOTOR_TX_LATCHED,
    MOTOR_PORT,
    MOTOR_TX_STALLED,
    MOTOR_UART,
    MOTOR_KEEP_TIMEOUT,
    MOTOR_BAD_REPLY,
    MOTOR_SHORT_REPLY,
    MOTOR_STOPPED,
    MOTOR_ALL_STOPPED,
    MOTOR_EXPIRED,
    MOTOR_BUSY,
    MOTOR_JOG_QUEUED,
    MOTOR_JOG_TX,
    MOTOR_TURN_DONE,
    MOTOR_MOVE_DONE,
    MOTOR_TRAVEL_FREE,
    MOTOR_TRAVEL_LOCK,
    MOTOR_CONTROL_TIMEOUT,
    MOTOR_NAV_STALE,
    MOTOR_NAV_DEVIATION,
    MOTOR_TURN_REVERSED,
    MOTOR_TURN_TIMEOUT,
    MOTOR_TURN_STALLED,
    MOTOR_ENCODER_LOST,
    MOTOR_ARM,
    MOTOR_SPIN_BEGIN,
    MOTOR_SPIN_END,
    MOTOR_SPIN_CONFIG,
    MOTOR_SPIN_FAULT,
    MOTOR_XY_INVALID, MOTOR_XY_DISAGREE, MOTOR_XY_LIMIT, MOTOR_STOP_TIMEOUT, MOTOR_POSE_LOST, MOTOR_OVERLOAD
} MotorEventKind;

typedef struct {
    MotorEventKind kind;
    ArmReport arm;
    ZdtReply reply;
    uint8_t rx[8], rx_len;
    int32_t delta_md, error_md, peak_md;
    int32_t diameter_um, ratio_milli, cross_mm, max_cross_mm;
    int32_t wheel_delta_mm, wheel_cross_mm;
    PositionSource source;
    uint16_t rpm, target_mm, strafe_pct;
    uint16_t spin_ppr;
    uint8_t spin_turns;
    bool line_xy, automatic;
    char direction;
} MotorEvent;

typedef enum { NAV_IDLE, NAV_LOCK, NAV_TURN, NAV_MOVE } NavMode;
typedef struct {
    NavMode mode;
    DriveReport report;
    bool line_xy;
    bool lateral;
    PositionSource source;
    bool distance_valid; /* 本次定距已有有效的沿程与横偏，停车后保留 */
    int32_t distance_along_mm, distance_cross_mm;
    int32_t selected_along_mm, selected_cross_mm; /* 同一有效采样的所选定位结果 */
    bool distance_reverse;
    uint8_t observer_mount;
    const char *observer_status; /* NULL 表示观测还在进行 */
    int32_t observer_x, observer_y;
} MotorNavigation;

/* 调度层只在本次请求完成后读取，不依赖可能被调试端丢弃的日志队列。 */
typedef struct {
    bool ok;
    MotorEventKind reason;
    ArmReport arm;
    int32_t error_mm, cross_mm;
    int32_t read_position; /* 单轴只读位置，统一每圈 65536 */
    bool track_sent;
} MotorOutcome;

bool MotorBus_Idle(void);
bool MotorBus_References(const ArmTeaching *points);
bool MotorBus_Result(MotorOutcome *out);
bool MotorBus_CheckStopped(uint32_t now);
bool MotorBus_ConfirmDistanceStop(uint32_t now);

/* 航点跟踪独占轮组。每轮位置均读过一次后才发布累计计数，不能用目标速度代替反馈。 */
#define WAYPOINT_LEASE_MS 240U
typedef struct {
    uint32_t counts[WHEEL_COUNT];
    float ahead_counts[WHEEL_COUNT];
    WheelReference aligned;
    uint32_t frame;
} WheelOdometry;
bool MotorBus_TrackBegin(const DriveSettings *settings, uint16_t rpm, ChassisVector demand,
                         uint32_t stamp);
void MotorBus_TrackUpdate(ChassisVector demand, uint32_t stamp);
WheelOdometry MotorBus_TrackRead(void);
void MotorBus_TrackStop(void);
bool MotorBus_TrackFinal(uint32_t now);

/* Scheduler adapter. Return false if no matching reply arrived in time. */
bool Dispatch_Control(const DriveCycle *cycle, DriveOutput *output);

/* Submit copies in caller context. Only the bus task handles USART3. */
bool MotorBus_Arm(const ArmRequest *request, uint32_t now);
bool MotorBus_Drive(const DriveGoal *goal, const DriveSettings *settings, uint32_t now);
bool MotorBus_Jog(uint8_t id, bool reverse, uint16_t pulses, uint32_t now);
bool MotorBus_Spin(uint8_t id, bool reverse, uint8_t turns, uint16_t rpm, uint32_t now);
bool MotorBus_Query(uint8_t id, uint8_t code, uint32_t now);
bool MotorBus_Scan(uint32_t now);
void MotorBus_Keep(uint32_t now);
void MotorBus_Stop(void);
void MotorBus_Abort(void);
void MotorBus_SetTolerant(bool enabled);
void MotorBus_Poll(uint32_t now);
bool MotorBus_Next(MotorEvent *event, uint32_t *dropped);
MotorNavigation MotorBus_Navigation(void);
#endif
