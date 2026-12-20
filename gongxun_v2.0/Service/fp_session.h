#ifndef GX_FP_SESSION_H
#define GX_FP_SESSION_H
#include "fp_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 无外设副作用。帧序号只做传输去重，机械臂按任务步号保证重复命令不重复执行。 */
typedef enum { FP_IGNORE, FP_STOP, FP_DRIVE, FP_ARM, FP_ABORT, FP_ADVICE } FpEvent;

typedef struct {
    uint32_t last_ms, arm_ms;
    FpFrame action;
    uint16_t last_seq;
    uint8_t arm_state, process[3], base[3], picked, placed;
    bool enabled, have_seq;
    const char *error;
} FpSession;

void FpSession_Init(FpSession *s, uint32_t now);
void FpSession_Enable(FpSession *s, uint32_t now);
FpEvent FpSession_Input(FpSession *s, const FpFrame *frame, uint32_t now, bool drive_busy);
void FpSession_Tick(FpSession *s, uint32_t now);
void FpSession_Fail(FpSession *s, const char *reason);
void FpSession_ArmDone(FpSession *s, bool ok);
void FpSession_Status(const FpSession *s, FpFrame *out, uint16_t seq, bool drive_busy);
void FpSession_Pose(FpFrame *out, uint16_t seq, uint16_t x, uint16_t y, uint16_t yaw, bool valid);

#ifdef __cplusplus
}
#endif
#endif
