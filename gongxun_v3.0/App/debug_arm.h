#ifndef GX_DEBUG_ARM_H
#define GX_DEBUG_ARM_H
#include "arm.h"

bool DebugArm_Parse(unsigned argc, char **argv, ArmRequest *request);
void DebugArm_Command(unsigned argc, char **argv, uint32_t now);
void DebugArm_Report(const ArmReport *report);
#endif
