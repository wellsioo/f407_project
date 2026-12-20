#ifndef GX_RECIPE_H
#define GX_RECIPE_H
#include "match.h"

typedef enum {
    READ_AXIS, MOVE_AXIS, SET_SERVO, SCAN_MAP, SCAN_CODE, DRIVE_LINE,
    AIM, CHECK_SLOT, VERIFY_DROP, UPDATE_DISPLAY, COMMIT_ONLY
} ActionType;

typedef struct {
    ActionType type;
    uint8_t channel;        /* 轴序号或舵机用途，非物理插座 */
    int32_t value;          /* 轴目标脉冲 / PWM 微秒 */
    FieldPoint end;         /* DRIVE_LINE 的终点 */
    Location where;
    uint8_t color;          /* 视觉期望，0 表示空环 */
    bool use_offset;        /* 复用空载观察得到的落点偏移 */
    bool transit;           /* DRIVE_LINE 中间转角航点 */
} Action;

#define MAX_ACTIONS 48U
typedef struct {
    Action actions[MAX_ACTIONS];
    unsigned count;
    bool overflow;
} Recipe;

PoseId Recipe_Pose(Location where);
const char *Recipe_Name(ActionType type);
void Recipe_Reset(Recipe *recipe);
void Recipe_Add(Recipe *recipe, ActionType type);
void Recipe_Check(Recipe *recipe);
void Recipe_Scan(Recipe *recipe, const RaceConfig *cfg);
typedef enum { LOOK_SOURCE, LOOK_DESTINATION, LOOK_DROP } LookAt;
/* 校准观察和真实动作共用目标选择。 */
Action Recipe_Observation(const Transfer *t, LookAt view);
void Recipe_Transfer(Recipe *recipe, const RaceConfig *cfg, const Transfer *move, bool park);
void Recipe_BlindTransfer(Recipe *recipe, const RaceConfig *cfg, const Transfer *move, bool park);
void Recipe_Fold(Recipe *recipe, const RaceConfig *cfg, const bool parked[ARM_AXES]);
#endif
