#ifndef GX_DRIVE_H
#define GX_DRIVE_H
#include "chassis.h"
#include "heading.h"

typedef enum { FORWARD, BACKWARD, LEFT, RIGHT, CCW, CW } DriveDirection;
typedef enum { DRIVE_STEP, DRIVE_SPEED, DRIVE_HOLD, DRIVE_MANUAL,
               DRIVE_LOCK, DRIVE_TURN, DRIVE_MOVE } DriveMode;

/* Units at the command boundary. Direction and mounting polarity are separate. */
typedef struct {
    DriveMode mode;
    DriveDirection direction;
    uint16_t rpm, pulses, degrees, distance_mm;
    bool telemetry, lock;
} DriveGoal;

/* 手动调试使用原有常量。自动转场从本轮只读参数复制一份几何和航向。 */
typedef struct {
    ChassisGeometry geometry;
    float ramp, brake, heading;
    uint32_t generation;
    uint16_t yaw_limit;
    uint16_t settle_ms;
    bool transit;
} TravelCalibration;

typedef struct {
    int8_t polarity[WHEEL_COUNT];
    HeadingGains lock, turn;
    float strafe_scale;
    TravelCalibration travel;
} DriveSettings;

typedef struct {
    ChassisVector target;
    int8_t polarity[WHEEL_COUNT];
    bool hold, manual, telemetry, lock_heading;
    HeadingGains gains;
    int16_t turn_deg;
    uint16_t pulses, position_rpm, distance_mm;
    float strafe_scale;
    TravelCalibration travel;
} DriveRequest;

typedef struct {
    DriveRequest request;
    HeadingSample sample;
    int32_t encoder_delta[WHEEL_COUNT];
    uint32_t now;
    bool start, emit;
} DriveCycle;

typedef struct {
    int32_t goal_md, error_md, delta_md, output_mrpm, peak_md;
    int32_t cross_mm;  /* 定距时垂直于本段的带符号位移。沿 X 行驶时为 +Y，沿 Y 时为 +X。 */
} DriveReport;

typedef enum { DRIVE_OK, DRIVE_NEED_IMU, DRIVE_FAULT, DRIVE_INVALID, DRIVE_DONE } DriveStatus;
typedef struct {
    DriveStatus status;
    HeadingStatus fault;
    DriveReport report;
    AxisTarget axes[AXIS_COUNT];
} DriveOutput;

bool Drive_Prepare(const DriveGoal *goal, const DriveSettings *settings, DriveRequest *request);
/* Single writer in the control task. Each new action starts with start=true. */
void Drive_Update(const DriveCycle *cycle, DriveOutput *result);
#endif
