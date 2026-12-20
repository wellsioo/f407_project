#ifndef GX_ARM_LINK_H
#define GX_ARM_LINK_H
#include "arm.h"
#include "zdt_xs.h"

/* Run exclusively from the motor bus task. No direct peripheral access. */
typedef enum { LINK_WAIT, LINK_WRITE, LINK_PROGRESS, LINK_COMPLETE, LINK_FAILED } ArmLinkStep;
void ArmLink_Begin(const ArmRequest *request, uint32_t now);
void ArmLink_Feed(uint8_t byte, uint32_t now);
ArmLinkStep ArmLink_Poll(uint32_t now, bool writable, ZdtFrame *frame);
const ArmReport *ArmLink_Report(void);
bool ArmLink_InMotion(void);
void ArmLink_Fail(ArmError error);
void ArmLink_EndRun(void);
#endif
