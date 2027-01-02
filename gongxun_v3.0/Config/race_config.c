#include "race_config.h"
#include "robot_config.h"
#include <stddef.h>
#include <string.h>

/* WPF 也直接读取这个表。中文只供人和上位机使用，不占板端 Flash。 */
#define LEGACY(member, initial, lo, hi)
#define FIELD(member, initial, lo, hi) \
    {#member, initial, lo, hi, (unsigned)offsetof(RaceConfig, member)},
const RaceField race_fields[] = {
#include "race_fields.def"
};
#undef FIELD
#undef LEGACY
const unsigned race_field_count = sizeof(race_fields) / sizeof(race_fields[0]);

int32_t RaceConfig_Get(const RaceConfig *cfg, const RaceField *f)
{
    return *(const int32_t *)((const uint8_t *)cfg + f->offset);
}

bool RaceConfig_Set(RaceConfig *cfg, const RaceField *f, int32_t value)
{
    if (!f || value < f->min || value > f->max) return false;
    *(int32_t *)((uint8_t *)cfg + f->offset) = value;
    return true;
}

void RaceConfig_Default(RaceConfig *cfg)
{
    unsigned i;
    memset(cfg, 0, sizeof(*cfg));
    for (i = 0; i < race_field_count; ++i)
        RaceConfig_Set(cfg, &race_fields[i], race_fields[i].initial);
}

const RaceField *RaceConfig_Find(const char *key)
{
    unsigned i;
    for (i = 0; i < race_field_count; ++i)
        if (!strcmp(race_fields[i].key, key)) return &race_fields[i];
    return NULL;
}

/* 键名、顺序、数值都参与校验，避免上位机缺一行或误发给另一个版本。 */
uint32_t RaceConfig_HashField(uint32_t hash, const char *key, uint32_t value)
{
    while (*key) hash = (hash ^ (uint8_t)*key++) * 16777619U;
    for (unsigned k = 0; k < 4; ++k) {
        hash = (hash ^ (value & 255U)) * 16777619U;
        value >>= 8;
    }
    return hash;
}

uint32_t RaceConfig_Hash(const RaceConfig *cfg)
{
    uint32_t hash = 2166136261U;
    for (unsigned i = 0; i < race_field_count; ++i) {
        const RaceField *f = &race_fields[i];
        hash = RaceConfig_HashField(hash, f->key, (uint32_t)RaceConfig_Get(cfg, f));
    }
    return hash;
}

bool RaceConfig_InRange(const RaceConfig *cfg, ArmAxis axis, int32_t pulses)
{
    return (unsigned)axis < ARM_AXES &&
           pulses >= cfg->axis[axis].min && pulses <= cfg->axis[axis].max;
}

/* 均用有符号的轴坐标返回。调试页传入的临时目标不能参与求边界。 */
int32_t RaceConfig_TrayFloor(const RaceConfig *c)
{
    int32_t depth = c->tray_depth;
    if (!depth) {
        depth = INT32_MAX;
        for (unsigned i = TRAY_1; i <= TRAY_3; ++i) {
            int32_t d = (c->safe_lift - c->pose[i].lift) * c->lift_sign;
            if (d < depth) depth = d;
        }
    }
    return depth > 0 ? c->safe_lift - depth * c->lift_sign : c->safe_lift;
}

static bool tray_sector(const RaceConfig *c, int32_t rotate)
{
    int32_t lo=c->folded_rotate, hi=lo;
    for (unsigned i=TRAY_1;i<=TRAY_3;i++) {
        if (c->pose[i].rotate<lo) lo=c->pose[i].rotate;
        if (c->pose[i].rotate>hi) hi=c->pose[i].rotate;
    }
    return rotate>=lo-c->start_tolerance && rotate<=hi+c->start_tolerance;
}

bool RaceConfig_StationJog(const RaceConfig *c, int32_t rotate, int32_t reach)
{
    return !tray_sector(c,rotate) &&
        (reach-c->folded_reach)*c->reach_sign>c->start_tolerance;
}

int32_t RaceConfig_LiftFloor(const RaceConfig *c, int32_t rotate, int32_t reach)
{
    int32_t floor = RaceConfig_TrayFloor(c);
    int32_t ext = (reach - c->folded_reach) * c->reach_sign;
    int32_t margin = c->start_tolerance;
    int32_t end = c->lift_sign > 0 ? c->axis[ARM_LIFT].min : c->axis[ARM_LIFT].max;
    if (ext <= margin) return c->safe_lift;
    if ((end - floor) * c->lift_sign > 0) floor = end;
    /* 车内扇区是独立硬约束。同角或未测工位不能关闭保护。 */
    if (tray_sector(c,rotate)) return floor;

    /* 在车外，按同一工位的回转和伸长配对，不能拼接不同工位的最小值。 */
    for (unsigned i = 0; i < POSE_COUNT; ++i) {
        const ToolPose *p = &c->pose[i];
        int32_t required = (p->reach - c->folded_reach) * c->reach_sign;
        int32_t room = c->adjust_limit + margin;
        if (i >= TRAY_1 && i <= TRAY_3) continue;
        if (tray_sector(c,p->rotate)) continue;
        if (required <= margin || rotate < p->rotate - room || rotate > p->rotate + room) continue;
        if (ext >= required - room && ext >= required / 2) return end;
    }
    return floor;
}

bool RaceConfig_ArmSafeMove(const RaceConfig *c, ArmAxis axis, int32_t target,
                            const int32_t pos[ARM_AXES])
{
    if (!c || !pos || !c->lift_sign || !c->reach_sign ||
        !RaceConfig_InRange(c, axis, target)) return false;
    if (axis != ARM_LIFT) {
        int32_t delta = target - pos[axis];
        return (delta >= -c->start_tolerance && delta <= c->start_tolerance) ||
               (c->safe_lift - pos[ARM_LIFT]) * c->lift_sign <= c->start_tolerance;
    }
    /* 即使处于禁区也允许向上脱离。 */
    if ((target - pos[ARM_LIFT]) * c->lift_sign >= 0) return true;
    return (target - RaceConfig_LiftFloor(c, pos[ARM_ROTATE], pos[ARM_REACH])) * c->lift_sign >= 0;
}

static bool valid_pulse(const ServoLimit *s, int32_t us)
{
    return us >= s->low && us <= s->high;
}

static const char *check_servos(const RaceConfig *c, bool teaching)
{
    unsigned i, j;
    for (i = 0; i < SERVO_ROLES; ++i) {
        const ServoLimit *s = &c->servo[i];
        if (!s->port && i != CLAW) continue; /* 固定式料盘或雷达 */
        if (!s->port || s->low >= s->high) return "servo_range";
        for (j = 0; j < i; ++j)
            if (c->servo[j].port == s->port) return "servo_port";
    }
    if (teaching) return NULL;
    if (!valid_pulse(&c->servo[CLAW], c->open_us) ||
        !valid_pulse(&c->servo[CLAW], c->closed_us) ||
        c->open_us == c->closed_us) return "claw";
    for (i = 0; i < 3; ++i)
        if (c->servo[TRAY].port && !valid_pulse(&c->servo[TRAY], c->tray_us[i])) return "tray";
    if (c->servo[TRAY].port && (c->tray_us[0] == c->tray_us[1] ||
        c->tray_us[0] == c->tray_us[2] || c->tray_us[1] == c->tray_us[2]))
        return "tray_duplicate";
    if (c->servo[SCANNER].port && c->scan_in_us == c->scan_out_us) return "scanner";
    if (c->servo[SCANNER].port && (!valid_pulse(&c->servo[SCANNER], c->scan_in_us) ||
        !valid_pulse(&c->servo[SCANNER], c->scan_out_us))) return "scanner";
    return NULL;
}

/* 底盘停在同一处。固定料盘及同层三环不能依靠升降区分平面位置。 */
static bool separate_slots(const ToolPose *p)
{
    unsigned i, j;
    for (i = 0; i < 3; ++i)
        for (j = 0; j < i; ++j)
            if (p[i].rotate == p[j].rotate && p[i].reach == p[j].reach) return false;
    return true;
}

static const char *check_arm(const RaceConfig *c)
{
    unsigned i;
    if (!c->lift_sign || !c->reach_sign) return "axis_sign";
    if (!c->servo[TRAY].port && !separate_slots(&c->pose[TRAY_1])) return "tray_fixed";
    if (!separate_slots(&c->pose[PROCESS_1])) return "process_duplicate";
    if (!separate_slots(&c->pose[STORE_1])) return "store_duplicate";
    if (!separate_slots(&c->pose[STACK_1])) return "stack_duplicate";
    for (i = 0; i < POSE_COUNT; ++i) {
        const ToolPose *p = &c->pose[i];
        if (!RaceConfig_InRange(c, ARM_ROTATE, p->rotate) ||
            !RaceConfig_InRange(c, ARM_LIFT, p->lift) ||
            !RaceConfig_InRange(c, ARM_REACH, p->reach)) return "pose_range";
        if ((c->safe_lift - p->lift) * c->lift_sign <= 0 ||
            (p->reach - c->folded_reach) * c->reach_sign < 0) return "clearance";
        if (i >= TRAY_1 && i <= TRAY_3 &&
            (p->lift - RaceConfig_TrayFloor(c)) * c->lift_sign < 0) return "tray_depth";
        if ((p->lift - RaceConfig_LiftFloor(c,p->rotate,p->reach)) * c->lift_sign < 0)
            return "arm_clearance";
    }
    for (i = 0; i < 3; ++i)
        if ((c->pose[STACK_1+i].lift - c->pose[STORE_1+i].lift) * c->lift_sign <= 0)
            return "stack_height";
    return NULL;
}

static const char *check_drive_values(const RaceConfig *c)
{
    unsigned i;
    for (i = 0; i < race_field_count; ++i) {
        const RaceField *f = &race_fields[i];
        int32_t value = RaceConfig_Get(c, f);
        if (value < f->min || value > f->max) return f->key;
    }
    for (i = 0; i < 4; ++i)
        if (!c->motor_sign[i]) return "wheel_sign";
    if (c->brake > c->ramp) return "brake_ramp";
    return NULL;
}

static const char *check_docks(const RaceConfig *c)
{
    unsigned i;
    for (i = 0; i < DOCK_COUNT; ++i)
        if (c->dock[i].x % 25 || c->dock[i].y % 25) return "grid_25mm";
    return NULL;
}

bool RaceConfig_HasDatum(const RaceConfig *c)
{
    return c->datum_md[0]>=0 && c->datum_md[1]>=0 && c->datum_md[2]>=0;
}

/* 示教时允许任务点和舵机端点尚未测完。 */
const char *RaceConfig_CheckBench(const RaceConfig *c)
{
    unsigned i;
    const char *error = check_drive_values(c);
    if (error) return error;
    for (i = 0; i < ARM_AXES; ++i) {
        const AxisLimit *a = &c->axis[i];
        if (a->min >= a->max || a->min > 0 || a->max < 0) return "axis_range";
        if (a->ppr != 3200 && a->ppr != 6400) return "ppr";
    }
    if (!RaceConfig_InRange(c, ARM_LIFT, c->safe_lift) ||
        !RaceConfig_InRange(c, ARM_ROTATE, c->folded_rotate) ||
        !RaceConfig_InRange(c, ARM_REACH, c->folded_reach)) return "folded";
    if (!c->lift_sign || !c->reach_sign) return "axis_sign";
    if (c->datum_md[0]>=0 || c->datum_md[1]>=0 || c->datum_md[2]>=0) {
        if (!c->road_mode || !RaceConfig_HasDatum(c) ||
            c->folded_rotate || c->folded_reach)
            return "datum_config";
        /* A single-turn sample must resolve the entire home window on the
           same turn as the permanent zero. */
        if (c->safe_lift && (c->boot_signs<0 || c->safe_lift*c->lift_sign<0 ||
            c->safe_lift >= c->axis[ARM_LIFT].ppr/2-80 ||
            c->safe_lift <= 80-c->axis[ARM_LIFT].ppr/2)) return "datum_config";
        if (c->boot_rpm) {
            if (c->boot_signs<0 || c->boot_rpm<(int32_t)ARM_MIN_RPM) return "boot_angle";
            for (i=0;i<ARM_AXES;++i) if (c->boot_rpm>c->axis[i].rpm) return "boot_angle";
        }
    }
    if (c->road_mode) {
        if (c->torque_mnm)
            for (i=0; i<7; ++i) if (!c->kt[i]) return "torque_calibration";
        return check_servos(c, true);
    }
    if (c->tray_depth && !RaceConfig_InRange(c, ARM_LIFT, RaceConfig_TrayFloor(c)))
        return "tray_depth";
    return check_servos(c, true);
}

const char *RaceConfig_CheckRoute(const RaceConfig *c)
{
    const char *error = check_drive_values(c);
    return error ? error : check_docks(c);
}

const char *RaceConfig_Check(const RaceConfig *c)
{
    const char *error = RaceConfig_CheckBench(c);
    if (error) return error;
    error = check_docks(c);
    if (error) return error;
    if (c->qr_search_mm % 25) return "qr_search_mm";
    if (c->screen_port != 0 && c->screen_port != 2 && c->screen_port != 4)
        return "screen_port";
    if (c->rotate_x100 * c->reach_y100 == c->rotate_y100 * c->reach_x100)
        return "camera_matrix";
    error = check_arm(c);
    return error ? error : check_servos(c, false);
}
