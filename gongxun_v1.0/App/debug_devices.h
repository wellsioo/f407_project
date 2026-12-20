#ifndef GX_DEBUG_DEVICES_H
#define GX_DEBUG_DEVICES_H
#include <stdbool.h>
#include <stdint.h>

void DebugDevices_ReportCodes(void);
void DebugDevices_Poll(uint32_t now);
bool DebugDevices_Command(unsigned argc, char **argv, uint32_t now);
#endif
