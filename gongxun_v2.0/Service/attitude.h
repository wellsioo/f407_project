#ifndef GX_ATTITUDE_H
#define GX_ATTITUDE_H
#include "jy901s.h"
#include "heading.h"

typedef struct {
    bool interrupted;
    uint32_t angles, gyros, bad;
    int32_t drift_md;
    uint32_t span_md, peak_mdps;
} ProbeResult;

bool Attitude_Open(uint32_t baud);
void Attitude_Poll(uint32_t now);
HeadingSample Attitude_Heading(void);
bool Attitude_Read(JY901S *sample);
bool Attitude_StartProbe(void);
bool Attitude_TakeProbe(ProbeResult *result);

#endif
