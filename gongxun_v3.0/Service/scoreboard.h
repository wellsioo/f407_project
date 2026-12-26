#ifndef GX_SCOREBOARD_H
#define GX_SCOREBOARD_H

#include "race_config.h"

typedef enum { SCREEN_IDLE, SCREEN_WAIT, SCREEN_VERIFIED, SCREEN_FAULT } ScreenState;

/* 屏口仅由一方占用。待机时 debug 可测试，备赛和运行时交给 mission。
 * 传 NULL 任务码会以 --- 清掉旧轮次，显示两项零计数。 */
bool Screen_Start(const RaceConfig *cfg, const char *code, unsigned picked,
                  unsigned placed, bool initialize, uint32_t now);
bool Screen_StartMode(const RaceConfig *cfg, const char *code, unsigned picked,
                      unsigned placed, bool initialize, bool fast_counts, uint32_t now);
void Screen_BlindWrite(const RaceConfig *cfg, const char *code, unsigned picked,
                       unsigned placed);
void Screen_ShowFault(const RaceConfig *cfg, const char *code, unsigned picked,
                      unsigned placed, uint8_t fault_id, const char *stage);
ScreenState Screen_Poll(uint32_t now);
ScreenState Screen_State(void);
bool Screen_StockLayout(void);
const char *Screen_Error(void);
void Screen_Cancel(void);
#endif
