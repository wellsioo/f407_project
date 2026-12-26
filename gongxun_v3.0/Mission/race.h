#ifndef GX_RACE_H
#define GX_RACE_H
#include "recipe.h"
#include "route.h"

#define DOCK_TURN_MAX_RPM 30U

typedef enum { RACE_IDLE, RACE_RUNNING, RACE_DONE, RACE_FAULT } RaceState;
/* 空场分段联调的站点编号，同时用于上位机串口协议。 */
typedef enum { SITE_NONE, SITE_HOME1, SITE_HOME2, SITE_QR, SITE_RAW, SITE_PROCESS, SITE_STORE } TestSite;

typedef struct {
    uint32_t frame, age_ms;
    uint8_t color, slot, confidence;
    int16_t dx, dy;            /* 图像右、下为正，单位像素 */
    bool stable;               /* 视觉端判定静止、直立，码垛还要检查上层 */
} Observation;

typedef struct {
    Action action;
    uint32_t ticket;
} RaceOrder;

typedef struct {
    uint32_t ticket;
    const char *error;         /* NULL 为成功，其余为静态错误名 */
    char code[16];
    ObstacleMap map;
    Observation image;
} RaceReply;

typedef struct {
    int32_t rotate, reach, cost_rotate, cost_reach;
    uint32_t last_frame, started;
    uint8_t retries, consecutive, correcting;
    bool active, seen;
} Alignment;

/* 在调试口发布的是最后一帧快照。观察模式不下发任何执行器请求。 */
typedef struct {
    uint32_t ticket;
    Observation image;
    Action target;
    const char *result;
    uint8_t consecutive;
} Sight;

/* 由 mission 独占。cfg 在一轮内保持只读。每次最多一条未完成动作。 */
typedef struct {
    const RaceConfig *cfg;
    Match match;
    MatchStage segment;
    uint8_t batch, item;         /* 保留本动作开始时的批次和件号 */
    Transfer transfer;
    Recipe recipe;
    bool parked[ARM_AXES];       /* 从已完成的动作更新，发命令时不得提前更新 */
    int32_t pulse_us[SERVO_ROLES];
    unsigned index;
    FieldPoint position;
    ObstacleMap map;
    Route route;
    unsigned leg, qr_search;
    unsigned turn_before;       /* 转身前已完成的路线段数 */
    int heading_deg, dock_deg;  /* 车头场地航向。+X 为 0°，逆时针为正 */
    Alignment align;
    Sight sight;
    bool observing;
    bool blind_trial, endgame_home, offline_drive;
    TestSite test_target, test_next;
    unsigned test_step_mm;
    uint8_t tolerated;
    const char *last_warn;
    RaceState state;
    RaceOrder order;
    bool pending, driving, verified, holding, trial_check, final_display;
    bool segment_planned; /* 第一轮必须先生成检查动作，再允许结束本段。 */
    uint32_t started, action_at, duration, elapsed;
    const char *error;
} Race;

/* trial_number=0 跑全场，正式任务码只能在扫码动作获取。 */
bool Race_Begin(Race *race, const RaceConfig *cfg, uint32_t now,
                unsigned trial_number, const char *trial_code);
bool Race_BeginBlind(Race *race, const RaceConfig *cfg, uint32_t now,
                     unsigned trial_number, const char *trial_code);
bool Race_BeginChassis(Race *race, const RaceConfig *cfg, uint32_t now);
bool Race_BeginSegment(Race *r, const RaceConfig *cfg, uint32_t now, TestSite from,
                       TestSite to, bool advance, unsigned step_mm);
bool Race_BeginObservation(Race *race, const RaceConfig *cfg, uint32_t now,
                           unsigned transfer, const char *code, LookAt view);
void Race_NoteWarning(Race *race, const char *warn);
void Race_Fail(Race *race, const char *reason);
/* 重复调用返回同一 ticket，执行层按 ticket 只发一次运动。 */
const RaceOrder *Race_Next(Race *race, uint32_t now);
bool Race_Reply(Race *race, const RaceReply *feedback, uint32_t now);
#endif
