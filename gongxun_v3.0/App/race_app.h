#ifndef GX_RACE_APP_H
#define GX_RACE_APP_H
#include "race_config.h"
#include "drive.h"
#include "race.h"
typedef struct {
    TestSite from, to;
    uint16_t rpm;
    PositionSource source;
    bool advance, pose_control, survey;
    uint16_t turn_rpm;
} SegmentTest;
bool RaceApp_Segment(const RaceConfig *cfg, const SegmentTest *test);
bool RaceApp_Circuit(const RaceConfig *cfg, const SegmentTest *test);
typedef enum {
    RUN_DRY, RUN_AUTO, RUN_TRIAL, RUN_BLIND,
    RUN_LOOK_SOURCE, RUN_LOOK_DESTINATION, RUN_LOOK_DROP, RUN_CHASSIS
} RunMode;

/* debug 提交一次请求。mission 独占随后的一轮。 */
bool RaceApp_Request(const RaceConfig *cfg, RunMode mode, unsigned number, const char *code);
bool RaceApp_RequestMounted(const RaceConfig *cfg, RunMode mode, unsigned mount);
bool RaceApp_FromPower(const RaceConfig *cfg);
bool RaceApp_Stow(uint32_t ticket);
bool RaceApp_Go(uint32_t ticket);
bool RaceApp_Beat(uint32_t ticket);
/* 0 无人值守准备未启用，1/2 为已就绪的启停区，3 等待外设。 */
unsigned RaceApp_Standby(void);
bool RaceApp_Locked(void);
bool RaceApp_Abort(void);
bool RaceApp_FaultLatched(void);
void RaceApp_ClearFaultLatch(void);
void RaceApp_Poll(uint32_t now);
void RaceApp_Report(bool force);
#endif
