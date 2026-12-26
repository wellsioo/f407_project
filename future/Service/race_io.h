#ifndef GX_RACE_IO_H
#define GX_RACE_IO_H
#include "race.h"
#include "drive.h"

typedef struct {
    uint32_t ticket, started, tray_ready_at;
    HeadingSample initial;
    FieldPoint remainder;  /* 规划位置减轮式里程位置，沿下一段对应轴补回 */
    bool checking_stop, wheels_checked, waiting_tray, blind;
} RaceIo;

void RaceIo_Travel(const RaceConfig *cfg, TravelCalibration *travel);
bool RaceIo_Open(const RaceConfig *cfg, uint32_t now);
bool RaceIo_OpenMode(const RaceConfig *cfg, bool blind, uint32_t now);
bool RaceIo_Ready(uint32_t now);
bool RaceIo_ReadyMode(bool blind, uint32_t now);
void RaceIo_Start(RaceIo *io, const RaceConfig *cfg);
void RaceIo_StartMode(RaceIo *io, const RaceConfig *cfg, bool blind);
void RaceIo_Poll(RaceIo *io, Race *race, uint32_t now);
void RaceIo_Stop(void);
#endif
