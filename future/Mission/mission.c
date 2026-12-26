#include "mission.h"
#include <string.h>

void Mission_Reset(Mission *mission)
{
    memset(mission, 0, sizeof(*mission));
    mission->phase = MISSION_WAIT_CODE;
}

bool Mission_Receive(Mission *mission, const MissionInput *input)
{
    if (mission->phase != MISSION_WAIT_CODE) return false;
    mission->input = *input;
    mission->phase = MISSION_CHECK_CODE;
    return true;
}

/* A valid code finishes the bench check. This state machine has no actuators. */
void Mission_Step(Mission *mission)
{
    if (mission->phase != MISSION_CHECK_CODE) return;
    if (mission->input.text[15] == '\0' &&
        TaskCode_Parse(mission->input.text, &mission->plan))
        mission->phase = MISSION_VALID;
    else
        mission->phase = MISSION_REJECTED;
}
