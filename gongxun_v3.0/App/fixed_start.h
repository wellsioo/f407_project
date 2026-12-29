#ifndef GX_FIXED_START_H
#define GX_FIXED_START_H
#include "profile_store.h"

/* 采样期间不驱动电机。check_only 仅检查状态，保留现有参考。 */
bool FixedStart_Restore(const RaceConfig *cfg);
bool FixedStart_Begin(const RaceConfig *cfg, bool power, bool match, bool check_only, uint32_t now);
void FixedStart_Init(void);
void FixedStart_ReportWheels(void);
bool FixedStart_Busy(void);
const char *FixedStart_Last(void);
unsigned FixedStart_Axis(void);
bool FixedStart_Failed(void);
void FixedStart_Cancel(void);
void FixedStart_Poll(uint32_t now);
#endif
