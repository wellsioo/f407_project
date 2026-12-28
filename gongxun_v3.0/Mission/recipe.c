#include "recipe.h"
#include <string.h>

const char *Recipe_Name(ActionType type)
{
    static const char *const names[] = {
        "read", "axis", "servo", "map", "code", "drive",
        "aim", "slot", "verify", "show", "commit", "turn"
    };
    return (unsigned)type <= TURN_TO ? names[type] : "unknown";
}

PoseId Recipe_Pose(Location where)
{
    static const PoseId first[] = {RAW_POSE, TRAY_1, PROCESS_1, STORE_1, STACK_1};
    return (PoseId)(first[where.place] + where.slot - 1);
}

void Recipe_Reset(Recipe *r)
{
    r->count = 0;
    r->overflow = false;
}

static void append(Recipe *r, Action a)
{
    if (r->count >= MAX_ACTIONS) r->overflow = true;
    else r->actions[r->count++] = a;
}

void Recipe_Add(Recipe *r, ActionType type)
{
    Action a = {.type = READ_AXIS};
    a.type = type;
    append(r, a);
}

static void axis_at(Recipe *r, ArmAxis id, int32_t target, bool use_offset, Location where)
{
    Action a = {.type = READ_AXIS};
    a.type = MOVE_AXIS;
    a.channel = (uint8_t)id;
    a.value = target;
    a.use_offset = use_offset;
    a.where = where;
    append(r, a);
}

static void axis(Recipe *r, ArmAxis id, int32_t target, bool use_offset)
{
    Location none = {RAW, 0};
    axis_at(r, id, target, use_offset, none);
}

static void servo(Recipe *r, ServoRole role, int32_t width)
{
    Action a = {.type = READ_AXIS};
    a.type = SET_SERVO;
    a.channel = (uint8_t)role;
    a.value = width;
    append(r, a);
}

Action Recipe_Observation(const Transfer *t, LookAt view)
{
    Action a = {.type = AIM};
    a.where = view == LOOK_SOURCE ? t->source : t->destination;
    a.color = t->color;
    if (view == LOOK_DROP) a.type = VERIFY_DROP;
    else if (view == LOOK_SOURCE && t->source.place == ONBOARD) a.type = CHECK_SLOT;
    else if (view == LOOK_DESTINATION && t->destination.place != STACK) a.color = 0;
    return a;
}

void Recipe_Check(Recipe *r)
{
    unsigned i;
    for (i = 0; i < ARM_AXES; ++i) {
        Action a = {.type = READ_AXIS};
        a.type = READ_AXIS;
        a.channel = (uint8_t)i;
        append(r, a);
    }
}

void Recipe_Scan(Recipe *r, const RaceConfig *c)
{
    if (!c->chassis_only && c->servo[SCANNER].port) servo(r, SCANNER, c->scan_out_us);
    Recipe_Add(r, SCAN_MAP);
    if (!c->chassis_only && c->servo[SCANNER].port) servo(r, SCANNER, c->scan_in_us);
}

/* 全程只在安全高度、伸缩已收回时转动底座。放料时会复用先前的视觉偏移。 */
static void approach(Recipe *r, ToolPose p, bool reuse)
{
    axis(r, ARM_ROTATE, p.rotate, reuse);
    axis(r, ARM_REACH, p.reach, reuse);
}

static void vertical_pick(Recipe *r, const RaceConfig *c, ToolPose src, Location where)
{
    axis_at(r, ARM_LIFT, src.lift, false, where);
    servo(r, CLAW, c->closed_us);
    axis(r, ARM_LIFT, c->safe_lift, false);
    axis(r, ARM_REACH, c->folded_reach, false);
}

static void vertical_drop(Recipe *r, const RaceConfig *c, ToolPose dst, Location where)
{
    axis_at(r, ARM_LIFT, dst.lift, false, where);
    servo(r, CLAW, c->open_us);
    axis(r, ARM_LIFT, c->safe_lift, false);
}

static void build_transfer(Recipe *r, const RaceConfig *c, const Transfer *t, bool park, bool blind)
{
    bool from_car = t->source.place == ONBOARD;
    unsigned pocket = from_car ? t->source.slot : t->destination.slot;
    ToolPose src = c->pose[Recipe_Pose(t->source)];
    ToolPose dst = c->pose[Recipe_Pose(t->destination)];

    /* 托盘只能在夹爪收高后换槽，不能把料盘号当成场地环号。 */
    if (c->servo[TRAY].port) servo(r, TRAY, c->tray_us[pocket-1]);
    servo(r, CLAW, c->open_us);

    /* 车上向场地放料，先空爪看落点，避免夹持物挡住镜头。
     * 第二层必须看见正确颜色的下层。接地后仅验证，不推料。 */
    if (from_car && !blind) {
        approach(r, dst, false);
        append(r, Recipe_Observation(t, LOOK_DESTINATION));
        axis(r, ARM_REACH, c->folded_reach, false);
    }

    approach(r, src, false);
    /* 车槽由任务库存指定。场地上的取料仍以视觉确认目标。 */
    if (!blind && !from_car) append(r, Recipe_Observation(t, LOOK_SOURCE));
    vertical_pick(r, c, src, t->source);

    approach(r, dst, from_car && !blind);
    vertical_drop(r, c, dst, t->destination);
    if (!blind) append(r, Recipe_Observation(t, LOOK_DROP));
    axis(r, ARM_REACH, c->folded_reach, false);
    /* 同一工位可以在高位缩臂后直接回转到下一点。离站前必须回到行车角。 */
    if (park) axis(r, ARM_ROTATE, c->folded_rotate, false);
}

void Recipe_Transfer(Recipe *r, const RaceConfig *c, const Transfer *t, bool park)
{
    build_transfer(r, c, t, park, false);
}

void Recipe_BlindTransfer(Recipe *r, const RaceConfig *c, const Transfer *t, bool park)
{
    build_transfer(r, c, t, park, true);
}

void Recipe_Fold(Recipe *r, const RaceConfig *c, const bool parked[ARM_AXES])
{
    if (!parked[ARM_LIFT]) axis(r, ARM_LIFT, c->safe_lift, false);
    if (!parked[ARM_REACH]) axis(r, ARM_REACH, c->folded_reach, false);
    if (!parked[ARM_ROTATE]) axis(r, ARM_ROTATE, c->folded_rotate, false);
}
