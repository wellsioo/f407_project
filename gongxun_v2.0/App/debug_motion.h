#ifndef GX_DEBUG_MOTION_H
#define GX_DEBUG_MOTION_H
#include <stdbool.h>
#include <stdint.h>
#include "drive.h"
#include "race_config.h"

void DebugMotion_Apply(const RaceConfig *cfg);

bool DebugMotion_Command(unsigned argc, char **v, uint32_t now);
void DebugMotion_Report(void);
#endif
