#ifndef GX_FP_ARM_H
#define GX_FP_ARM_H

#include "race_config.h"

/* mission 任务独占。准备前由调用方确认实测、授权和站点，期间 cfg 不得修改。
 * true 仅表示已受理。轮询到 !Busy 且 Error()==NULL 才能上报完成。
 * 仅在 Busy 时独占电机总线。失联或撤销许可须先 Cancel，不再推进动作。 */
bool FpArm_Prepare(const RaceConfig *cfg, uint32_t now);
bool FpArm_Start(unsigned op, unsigned lap, unsigned slot, unsigned ring, uint32_t now);
bool FpArm_RetractRadar(uint32_t now);
void FpArm_Poll(uint32_t now);
bool FpArm_Busy(void);
const char *FpArm_Error(void);
void FpArm_Cancel(void);

#endif
