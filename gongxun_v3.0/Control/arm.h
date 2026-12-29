#ifndef GX_ARM_H
#define GX_ARM_H
#include <stdbool.h>
#include <stdint.h>

/* Encoder drift allowed when checking an existing reference after stopping. */
#define ARM_REFERENCE_DRIFT_COUNTS 512U

/* Positions are signed normalized motor counts (65536/rev). Only the UI and FD commands
 * use motor pulses. No mechanical zero, transmission or polarity is assumed. */
typedef enum { ARM_READ, ARM_ZERO, ARM_MARK, ARM_CLEAR, ARM_JOG, ARM_GOTO, ARM_RUN, ARM_TARGET } ArmAction;
typedef struct {
    ArmAction action;
    uint8_t id, point;  /* 0 = reference, 1 = A, 2 = B */
    int16_t pulses;
    uint16_t rpm;
    /* 比赛动作使用已标定的相对零点坐标。绝不直接调用驱动器的绝对回零。 */
    int32_t target, lower, upper;
    uint32_t expected_ppr;
    uint16_t guard_ms; /* 仅手动连续运动使用 */
    uint8_t read_retries; /* 只读查询容错重试次数（不影响 FD/F6 运动命令） */
    bool read_absolute; /* 采集永久基准时读取该轴的单圈绝对编码 */
    bool station_jog; /* 手动空爪示教，单次仅 6 轴低速小步 */
    bool fold_target, preview; /* 调试收车的长行程与三轴只读预检 */
    const struct RaceConfig *manual; /* debug 配置仅在总线空闲时能改写 */
} ArmRequest;

typedef enum {
    ARM_OK, ARM_ARGS, ARM_BUSY, ARM_OFFLINE, ARM_PROTOCOL, ARM_CONFIG,
    ARM_MODE, ARM_RESPONSE, ARM_FAULT, ARM_LIMIT, ARM_MOVING, ARM_RANGE,
    ARM_SPEED, ARM_UNREFERENCED, ARM_UNMARKED, ARM_CHANGED, ARM_TIMEOUT,
    ARM_LEASE, ARM_REVERSED, ARM_STALLED, ARM_TX, ARM_UART, ARM_CANCELED, ARM_ACK,
    ARM_BRAKE, ARM_COLLISION, ARM_LOW_LIFT, ARM_OVERLOAD, ARM_OVERSHOOT
} ArmError;

typedef struct {
    int32_t position;
    int16_t rpm;
    uint16_t flags, microsteps;
    uint32_t ppr;
    uint8_t response, pulse_mode;
    uint16_t options;
} ArmSample;

typedef struct {
    uint8_t valid;
    bool settle;
    bool settle_bounded;
    uint16_t options;
    int32_t point[3], last;
    int32_t settle_lo, settle_hi;
} ArmTeaching;

typedef struct {
    int32_t origin, target, commanded, pulses;
    uint32_t timeout_ms, best, last_progress_ms;
    int32_t reference, target_pulses;
    uint16_t tolerance_pulses, reach_settle_ms;
    uint8_t stable, emm_accel;
    bool rotate, trim;
    bool bounded;
    int32_t lower, upper; /* 运行中检查的编码器计数 */
} ArmMove;

typedef struct {
    uint8_t id;
    ArmAction action;
    ArmError error;
    bool moving;
    ArmSample sample;
    uint16_t absolute, phase_ma;
    bool has_absolute;
    uint8_t valid;
    int32_t relative, a, b;
    int32_t lo, hi, target;
    bool has_limits;
} ArmReport;

bool Arm_Valid(const ArmRequest *request);
bool Arm_IsMotion(const ArmRequest *request);
const char *Arm_ErrorName(ArmError error);
ArmError Arm_Health(const ArmSample *sample);
/* 设置当前姿态在本次坐标系中的读数。只做计算，不给驱动器下发指令。 */
ArmError Arm_Reference(const ArmSample *sample, uint32_t ppr, int32_t offset,
                       int32_t low, int32_t high, ArmTeaching *result);
ArmError Arm_Prepare(const ArmRequest *request, const ArmSample *sample,
                     ArmTeaching *teach, ArmMove *move);
void Arm_ExpectStoppedReference(ArmTeaching *teach, int32_t current, int32_t endpoint);
ArmError Arm_CheckRun(const ArmRequest *request, const ArmMove *move, const ArmSample *sample);
ArmError Arm_Observe(ArmMove *move, const ArmSample *sample, uint32_t elapsed, bool *done);
bool Arm_TrimReady(const ArmRequest *request, const ArmMove *move, const ArmSample *sample,
                   const ArmTeaching *teach);
void Arm_Describe(const ArmTeaching *teach, ArmReport *report);
int32_t Arm_PhaseDelta(uint16_t absolute, int32_t zero_md);
#endif
