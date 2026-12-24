#ifndef GX_IMU_XY_H
#define GX_IMU_XY_H
#include "jy901s.h"

/* 原始积分供短途台架试验。停车后才可计算的零速修正只用于对照。 */
typedef enum { XY_STILL, XY_MOVE, XY_MANUAL, XY_OBSERVE, XY_CHANNELS } XYChannel;
typedef struct {
    const char *status;
    uint32_t ms;
    int32_t x, y, raw_x, raw_y;
    int32_t vx, vy;
    int32_t peak_x, peak_y;
} XYResult;

typedef struct {
    const char *error;
    bool active;
    uint32_t start;
    float yaw, bias[2], previous[2], velocity[2], distance[2];
    float peak[2];
} XYRun;

typedef struct {
    uint32_t frame, bad, last, quiet_since, quiet_count;
    float mean[2], yaw;
    bool valid;
    const char *issue;
    XYRun run[XY_CHANNELS];
} ImuXY;

void ImuXY_Update(ImuXY *xy, const JY901S *sample);
const char *ImuXY_Ready(const ImuXY *xy, uint32_t now);
void ImuXY_Begin(ImuXY *xy, XYChannel channel, uint32_t now);
XYResult ImuXY_End(ImuXY *xy, XYChannel channel, uint32_t now);
XYResult ImuXY_Peek(const ImuXY *xy, XYChannel channel, uint32_t now);
#endif
