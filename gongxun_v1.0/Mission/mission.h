#ifndef GX_MISSION_H
#define GX_MISSION_H

#include "task_code.h"

/* One decoded line, owned by value. Current sources are debug and U12. */
typedef struct { char text[16]; } MissionInput;

typedef enum {
    MISSION_WAIT_CODE, MISSION_CHECK_CODE, MISSION_VALID, MISSION_REJECTED
} MissionPhase;

typedef struct {
    MissionPhase phase;
    MissionInput input;
    TaskCode plan;
} Mission;

bool Mission_Receive(Mission *mission, const MissionInput *input);
void Mission_Step(Mission *mission);
void Mission_Reset(Mission *mission);

#endif
