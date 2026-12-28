#ifndef GX_FIXED_START_H
#define GX_FIXED_START_H
#include "profile_store.h"

/* 冷启动读取三轴，只有显式保存的非零 boot_rpm 可触发 5 轴旋转。 */
bool FixedStart_Restore(const RaceConfig *cfg);
bool FixedStart_Begin(const RaceConfig *cfg, bool power, bool match, uint32_t now);
void FixedStart_Init(void);
void FixedStart_ReportWheels(void);
bool FixedStart_Busy(void);
const char *FixedStart_Last(void);
unsigned FixedStart_Axis(void);
bool FixedStart_Failed(void);
void FixedStart_Cancel(void);
void FixedStart_Poll(uint32_t now);
#endif
