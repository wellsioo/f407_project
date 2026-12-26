#ifndef GX_FP_APP_H
#define GX_FP_APP_H
#include "race_config.h"

bool FpApp_Busy(void);
bool FpApp_Start(const RaceConfig *cfg, uint16_t x, uint16_t y, uint16_t yaw, bool listen);
bool FpApp_StartDriveCheck(const RaceConfig *cfg, uint16_t x, uint16_t y, uint16_t yaw, uint16_t rpm);
bool FpApp_Abort(void);
bool FpApp_Go(uint32_t ticket);
bool FpApp_Beat(uint32_t ticket);
bool FpApp_Finish(void);
void FpApp_Report(bool force);
void FpApp_Poll(uint32_t now);
#endif
