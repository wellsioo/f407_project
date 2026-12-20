#ifndef GX_FIXED_START_H
#define GX_FIXED_START_H
#include "profile_store.h"

/* 只读驱动器。调用者须先互锁手动、比赛和参数接口。 */
bool FixedStart_Begin(const RaceConfig *cfg, bool power, bool match, uint32_t now);
void FixedStart_Init(void);
bool FixedStart_Busy(void);
const char *FixedStart_Last(void);
unsigned FixedStart_Axis(void);
bool FixedStart_Failed(void);
void FixedStart_Cancel(void);
void FixedStart_Poll(uint32_t now);
#endif
