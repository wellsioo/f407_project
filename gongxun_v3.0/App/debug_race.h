#ifndef GX_DEBUG_RACE_H
#define GX_DEBUG_RACE_H
#include <stdbool.h>
#include "arm.h"
#include <stdint.h>
void DebugRace_Init(void);
void DebugRace_Boot(uint32_t now);
void DebugRace_BoundArm(ArmRequest *request);
void DebugRace_Poll(uint32_t now);
bool DebugRace_Command(unsigned argc, char **argv, uint32_t now);
#endif
