#ifndef GX_PROCESS_TEST_H
#define GX_PROCESS_TEST_H
#include "race_config.h"
#include "arm.h"

typedef struct {
    ToolPose tray, ring;
    uint8_t slot, station, color;
    uint16_t rpm;
} ProcessTestSetup;

bool ProcessTest_Active(void);
const char *ProcessTest_Begin(const RaceConfig *cfg, const ProcessTestSetup *setup, uint32_t now);
bool ProcessTest_Step(uint32_t id, unsigned step, uint32_t now);
bool ProcessTest_Keep(uint32_t id, uint32_t now);
void ProcessTest_Stop(void);
void ProcessTest_Report(void);
void ProcessTest_Poll(uint32_t now);
void ProcessTest_ArmProgress(const ArmReport *report);
#endif
