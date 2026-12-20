#ifndef GX_DEBUG_MOTION_H
#define GX_DEBUG_MOTION_H
#include <stdbool.h>
#include <stdint.h>
#include "drive.h"

void DebugMotion_SetTravel(const TravelCalibration *travel);

bool DebugMotion_Command(unsigned argc, char **v, uint32_t now);
void DebugMotion_Report(void);
#endif
