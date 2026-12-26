#ifndef GX_PI_DIAG_H
#define GX_PI_DIAG_H

#include "race_config.h"

/* 由 debug 任务轮询，和比赛、手动运动互斥。不直接操作相机或执行器。 */
void PiDiag_Reset(void);
bool PiDiag_Busy(void);
void PiDiag_Command(unsigned argc, char **argv, const RaceConfig *cfg, bool idle, uint32_t now);
void PiDiag_Poll(uint32_t now);
void PiDiag_Cancel(void);

#endif
