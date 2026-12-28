#ifndef GX_DRIVE_H
#define GX_DRIVE_H
#include "chassis.h"
#include "heading.h"

typedef enum { FORWARD, BACKWARD, LEFT, RIGHT, CCW, CW } DriveDirection;
/* 零初始化保留编码器里程计。试验模式只绑定本次平移。 */
typedef enum { LOC_ENCODER, LOC_IMU, LOC_KALMAN = 3 } PositionMode; /* 协议 2 留空，拒绝旧惯性融合命令。 */
typedef struct {
    PositionMode mode;
    uint8_t mount; /* 模块 +X 朝车头、左、尾、右分别为 1..4 */
} PositionSource;
typedef enum { DRIVE_STEP, DRIVE_SPEED, DRIVE_HOLD, DRIVE_MANUAL,
               DRIVE_LOCK, DRIVE_TURN, DRIVE_MOVE } DriveMode;

/* Units at the command boundary. Direction and mounting polarity are separate. */
typedef struct {
    DriveMode mode;
    DriveDirection direction;
    uint16_t rpm, pulses, degrees, distance_mm;
    bool telemetry, lock, line_xy;
    PositionSource source;
} DriveGoal;

/* 手动调试使用原有常量。自动转场从本轮只读参数复制一份几何和航向。 */
typedef struct {
    ChassisGeometry geometry;
    float ramp, brake, heading;
    uint32_t generation;
    uint16_t yaw_limit;
    bool cautious_stop; /* 空场巡航、分段测试额外预留车轮响应时间 */
    bool pose_control;  /* 航点目标在本段固定坐标系中分解成沿程、横向和航向 */
    int16_t cross_target_mm;
    uint16_t arrival_mm;
} TravelCalibration;

typedef struct {
    int8_t polarity[WHEEL_COUNT];
    HeadingGains lock, turn;
    float strafe_scale;
    TravelCalibration travel;
    bool fine; /* 视觉整度、整毫米修正 */
} DriveSettings;

typedef struct {
    ChassisVector target;
    int8_t polarity[WHEEL_COUNT];
    bool hold, manual, telemetry, lock_heading, waypoint, line_xy, fine;
    PositionSource source;
    HeadingGains gains;
    int16_t turn_deg;
    uint16_t pulses, position_rpm, distance_mm;
    float strafe_scale;
    TravelCalibration travel;
} DriveRequest;

/* IMU snapshot taken at the common (oldest) wheel timestamp. */
typedef struct {
    float phase;
    uint32_t angle_ms;
    bool heading_valid;
} WheelReference;

typedef struct {
    DriveRequest request;
    HeadingSample sample;
    bool inertial_valid;
    int32_t inertial_x, inertial_y; /* 模块起步坐标，mm，未经停车后零速修正 */
    int32_t encoder_delta[WHEEL_COUNT];
    WheelReference aligned;
    /* Counts newer than the common timestamp are carried into the next frame. */
    float ahead_counts[WHEEL_COUNT];
    bool complete_frame, stopped_verified;
    uint32_t now;
    bool start, emit;
} DriveCycle;

typedef struct {
    int32_t goal_md, error_md, delta_md, output_mrpm, peak_md;
    int32_t integral_mrpm;
    int32_t sampled_cross_mm, max_cross_mm, trim_mrpm, along_mm;
    int32_t wheel_delta_mm, wheel_cross_mm;
    int32_t kf_x_mm, kf_y_mm, kf_yaw_md, imu_yaw_md, wheel_yaw_md;
    uint32_t kf_frames;
    int32_t cross_mm;  /* 定距时垂直于本段的带符号位移。沿 X 行驶时为 +Y，沿 Y 时为 +X。 */
} DriveReport;

typedef enum { DRIVE_OK, DRIVE_NEED_IMU, DRIVE_FAULT, DRIVE_INVALID, DRIVE_DONE,
               DRIVE_XY_INVALID, DRIVE_XY_DISAGREE, DRIVE_XY_LIMIT, DRIVE_STOP_TIMEOUT,
               DRIVE_POSE_LOST } DriveStatus;
typedef struct {
    DriveStatus status;
    HeadingStatus fault;
    DriveReport report;
    AxisTarget axes[AXIS_COUNT];
} DriveOutput;

bool Drive_SourceValid(PositionSource source);
bool Drive_Prepare(const DriveGoal *goal, const DriveSettings *settings, DriveRequest *request);
/* Single writer in the control task. Each new action starts with start=true. */
void Drive_Update(const DriveCycle *cycle, DriveOutput *result);
#endif
