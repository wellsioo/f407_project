#ifndef GX_ARM_FOLD_H
#define GX_ARM_FOLD_H

#include "race_config.h"

void ArmFold_Init(void);
bool ArmFold_Busy(void);
void ArmFold_Begin(const RaceConfig *cfg, uint16_t rpm, bool home, uint32_t now);
bool ArmFold_Done(void);
unsigned ArmFold_Axis(void);
void ArmFold_Keep(uint32_t now);
void ArmFold_Cancel(void);
void ArmFold_Poll(uint32_t now);

#endif
