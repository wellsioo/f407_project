#ifndef GX_ARM_H
#define GX_ARM_H
#include <stdbool.h>
#include <stdint.h>

/* Positions are signed Emm encoder counts. Only the UI and FD commands
 * use motor pulses. No mechanical zero, transmission or polarity is assumed. */
typedef enum { ARM_READ, ARM_ZERO, ARM_MARK, ARM_CLEAR, ARM_JOG, ARM_GOTO, ARM_RUN } ArmAction;
typedef struct {
    ArmAction action;
    uint8_t id, point;  /* 0 = reference, 1 = A, 2 = B */
    int16_t pulses;
    uint16_t rpm;
} ArmRequest;

typedef enum {
    ARM_OK, ARM_ARGS, ARM_BUSY, ARM_OFFLINE, ARM_PROTOCOL, ARM_CONFIG,
    ARM_MODE, ARM_RESPONSE, ARM_FAULT, ARM_LIMIT, ARM_MOVING, ARM_RANGE,
    ARM_SPEED, ARM_UNREFERENCED, ARM_UNMARKED, ARM_CHANGED, ARM_TIMEOUT,
    ARM_LEASE, ARM_REVERSED, ARM_STALLED, ARM_TX, ARM_UART, ARM_CANCELED, ARM_ACK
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
    uint16_t options;
    int32_t point[3], last;
} ArmTeaching;

typedef struct {
    int32_t origin, target, pulses;
    uint32_t timeout_ms, best, last_progress_ms;
    uint8_t stable;
} ArmMove;

typedef struct {
    uint8_t id;
    ArmAction action;
    ArmError error;
    bool moving;
    ArmSample sample;
    uint8_t valid;
    int32_t relative, a, b;
} ArmReport;

bool Arm_Valid(const ArmRequest *request);
bool Arm_IsMotion(const ArmRequest *request);
ArmError Arm_Health(const ArmSample *sample);
ArmError Arm_Prepare(const ArmRequest *request, const ArmSample *sample,
                     ArmTeaching *teach, ArmMove *move);
ArmError Arm_Observe(ArmMove *move, const ArmSample *sample, uint32_t elapsed, bool *done);
void Arm_Describe(const ArmTeaching *teach, ArmReport *report);
#endif
