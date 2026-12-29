#ifndef GX_FIXED_START_H
#define GX_FIXED_START_H
#include "profile_store.h"

/* CONFIRM 是人工放行，只读，不触发回零。VERIFY 保留旧协议和冷启动的回零行为。 */
typedef enum { START_DATUM, START_VERIFY, START_CONFIRM } StartMode;
bool FixedStart_Restore(const RaceConfig *cfg);
bool FixedStart_Begin(const RaceConfig *cfg, bool power, bool match, StartMode mode, uint32_t now);
void FixedStart_Init(void);
void FixedStart_ReportWheels(void);
bool FixedStart_Busy(void);
const char *FixedStart_Last(void);
unsigned FixedStart_Axis(void);
bool FixedStart_Failed(void);
void FixedStart_Cancel(void);
void FixedStart_Poll(uint32_t now);
#endif
