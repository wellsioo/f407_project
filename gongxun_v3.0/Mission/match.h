#ifndef GX_MATCH_H
#define GX_MATCH_H
#include "task_code.h"
#include "race_config.h"

typedef enum {
    CHECK_ROBOT, SURVEY_FIELD, GO_QR, READ_QR, GO_RAW, LOAD_RAW,
    GO_PROCESS, UNLOAD_PROCESS, LOAD_PROCESS, GO_STORE, PLACE_BASE,
    PLACE_TOP, RETURN_HOME, FINISH
} MatchStage;

typedef enum { RAW, ONBOARD, PROCESS, STORAGE, STACK } Place;
typedef struct {
    Place place;
    uint8_t slot;                   /* 实物编号 1..3，转盘取料口恒为 1 */
} Location;

typedef struct {
    Location source, destination;
    uint8_t color;
} Transfer;

typedef struct {
    uint8_t tray[3], process[3], base[3], top[3]; /* 0 空，1..6 为已确认颜色 */
    uint8_t picked, placed;
} Inventory;

typedef struct {
    unsigned step;
    uint8_t item;                    /* 每组三件内部的 0..2 顺序 */
    bool trial;
    bool forced_home;                /* 容错时限临近强制跳过剩余动作回家 */
    char code[16];
    TaskCode plan;
    Inventory actual;
} Match;

void Match_Start(Match *m);
MatchStage Match_Stage(const Match *m);
uint8_t Match_Batch(const Match *m);  /* 1 或 2 */
const char *Match_StageName(MatchStage stage);
const char *Match_PlaceName(Place place);
bool Match_AcceptCode(Match *m, const char *code);
bool Match_Transfer(const Match *m, Transfer *move);
/* 只有执行器收到目标物料落位证据后才能提交。重复提交会被拒绝。 */
bool Match_Commit(Match *m, const Transfer *move);
void Match_Advance(Match *m);
void Match_ForceReturnHome(Match *m);
/* 转场前核对整车库存。单件测试永远没有行驶权限。 */
bool Match_CanDrive(const Match *m);
/* 单件台架测试。测试前由操作员按提示在指定站摆好这一件。 */
bool Match_Trial(Match *m, const char *code, unsigned transfer_number);
#endif
