#ifndef GX_ATTITUDE_H
#define GX_ATTITUDE_H
#include "jy901s.h"
#include "heading.h"
#include "imu_xy.h"

typedef struct {
    bool interrupted;
    uint32_t angles, gyros, bad;
    int32_t drift_md;
    uint32_t span_md, peak_mdps;
    XYResult xy;
} ProbeResult;

bool Attitude_Open(uint32_t baud);
void Attitude_Poll(uint32_t now);
HeadingSample Attitude_Heading(void);
bool Attitude_Read(JY901S *sample);
bool Attitude_StartProbe(void);
bool Attitude_TakeProbe(ProbeResult *result);
const char *Attitude_XYReady(void);
const char *Attitude_BeginMoveXY(void);
bool Attitude_MoveSample(uint32_t now, int32_t *x, int32_t *y, uint32_t *stamp);
XYResult Attitude_EndMoveXY(void);
XYResult Attitude_ManualXY(bool begin, bool finish);
void Attitude_BeginObservedXY(void);
XYResult Attitude_ObservedXY(bool finish, uint32_t now, uint8_t mount, float yaw_offset);

#endif
