/**
 * @file gx_robot.c
 * @brief 三轴机械臂和三盘转台。每次取放后先抬升再收回，固定雷达挡位。
 */
#include "gx_robot.h"
#include "gx_recipes.h"
#include <math.h>
#include <string.h>

volatile uint8_t gx_profile_ready;
#if !GX_USE_CALIBRATION
GxRecipe recipes[62];
GxRange axis_limits[4], pwm_limits[4];
uint8_t gx_radar_channel;

static int servo_ok(GxServo s, unsigned us) {
    return s.channel >= 1 && s.channel <= 4 && s.low >= 500 && s.high <= 2500 &&
           s.low < s.high && us >= s.low && us <= s.high &&
           s.wait_ms >= 100 && s.wait_ms <= 5000;
}

static int axis_ok(GxAxis a) {
    return a.id >= GX_ARM_YAW && a.id <= GX_ARM_REACH && (a.direction == 1 || a.direction == -1) &&
           a.speed && a.speed <= 300 && a.low < a.high && a.low > INT32_MIN;
}

/** @brief 将相对于机械零位的转数换成驱动器绝对位置。 */
static int move(GxRecipe *r, GxAxis a, double turns) {
    double target = a.zero + a.direction * turns * 3600.0;
    if (!isfinite(target) || target < a.low || target > a.high || r->count >= 20)
        return 0;
    r->points[r->count++] = (GxPoint){1, a.id, (int32_t)lround(target), a.speed, 0};
    return 1;
}

static int pwm(GxRecipe *r, GxServo s, uint16_t pulse) {
    if (!servo_ok(s,pulse) || r->count >= 20) return 0;
    r->points[r->count++] = (GxPoint){2, s.channel, pulse, 0, s.wait_ms};
    return 1;
}

/** @brief m1 Z20 前后轴。量化后的目标也必须处于 100 mm 设计行程内。 */
static int reach(GxRecipe *r, const GxRobot *m, float mm) {
    double scale = (double)m->reach_ratio * 3600.0 / (20.0 * 3.141592653589793);
    if (!(mm >= 0 && mm <= 100) || round((double)mm * scale) > 100.0 * scale) return 0;
    return move(r,m->reach,(double)mm * scale / 3600.0);
}

static int clear_arm(GxRecipe *r, const GxRobot *m) {
    return move(r,m->lift,m->clear_mm / m->lift_mm_per_rev) &&
           reach(r,m,m->retract_mm);
}

/** @brief 进站前已抬升并收回。仅在此姿态切盘及回转。 */
static int visit(GxRecipe *r, const GxRobot *m, GxPose p, int pick, unsigned slot) {
    if (!(p.lift_mm < m->clear_mm && p.reach_mm >= m->retract_mm)) return 0;
    if (slot && !pwm(r,m->tray,m->slot_us[slot-1])) return 0;
    if (pick && !pwm(r,m->gripper,m->open_us)) return 0;
    return move(r,m->yaw,(double)p.yaw_deg * (double)m->yaw_ratio / 360.0) &&
           reach(r,m,p.reach_mm) &&
           move(r,m->lift,p.lift_mm / m->lift_mm_per_rev) &&
           pwm(r,m->gripper,pick ? m->close_us : m->open_us) &&
           clear_arm(r,m);
}

static int compose(GxRecipe *r, const GxRobot *m, int op, int lap, int slot, int ring) {
    r->op=op; r->lap=lap; r->slot=slot; r->ring=ring;
    if (!clear_arm(r,m)) return 0;
    if (op == 6) return move(r,m->yaw,(double)m->park_deg * (double)m->yaw_ratio / 360.0);
    GxPose tray = m->slot[slot-1];
    if (op == 1) return visit(r,m,m->raw,1,0) && visit(r,m,tray,0,slot);
    if (op == 3) return visit(r,m,m->process[ring-1],1,0) && visit(r,m,tray,0,slot);
    GxPose to = op == 2 ? m->process[ring-1] :
                op == 4 ? m->store[ring-1] : m->stack[ring-1];
    return visit(r,m,tray,1,slot) && visit(r,m,to,0,0);
}

int gx_robot_init(const GxRobot *m) {
    gx_profile_ready = 0;
    memset(recipes,0,sizeof recipes);
    memset(axis_limits,0,sizeof axis_limits);
    memset(pwm_limits,0,sizeof pwm_limits);
    if (!m || m->verified != 1 || !axis_ok(m->lift) || !axis_ok(m->yaw) ||
        !axis_ok(m->reach) || m->yaw.id != GX_ARM_YAW || m->lift.id != GX_ARM_LIFT ||
        m->reach.id != GX_ARM_REACH || !isfinite(m->lift_mm_per_rev) ||
        !isfinite(m->yaw_ratio) || !isfinite(m->reach_ratio) ||
        !(m->lift_mm_per_rev > 0 && m->yaw_ratio > 0 && m->reach_ratio > 0) ||
        !servo_ok(m->gripper,m->open_us) || !servo_ok(m->gripper,m->close_us) ||
        m->open_us == m->close_us || m->radar_channel < 1 || m->radar_channel > 4 ||
        m->gripper.channel == m->tray.channel || m->radar_channel == m->tray.channel ||
        m->radar_channel == m->gripper.channel) return 0;
    GxAxis axes[] = {m->lift,m->yaw,m->reach};
    for (unsigned i=0;i<3;i++) {
        if (!servo_ok(m->tray,m->slot_us[i]) || m->slot_us[i]==m->slot_us[(i+1)%3] ||
            !(m->stack[i].lift_mm > m->store[i].lift_mm)) return 0;
        axis_limits[axes[i].id-GX_ARM_YAW]=(GxRange){axes[i].low,axes[i].high};
    }
    gx_radar_channel=m->radar_channel;
    pwm_limits[m->gripper.channel-1]=(GxRange){m->gripper.low,m->gripper.high};
    pwm_limits[m->tray.channel-1]=(GxRange){m->tray.low,m->tray.high};
    unsigned n=0;
    for (int lap=1;lap<=2;lap++) {
        if (!compose(&recipes[n++],m,6,lap,0,0)) return 0;
        for (int slot=1;slot<=3;slot++) {
            if (!compose(&recipes[n++],m,1,lap,slot,0)) return 0;
            for (int ring=1;ring<=3;ring++) {
                if (!compose(&recipes[n++],m,2,lap,slot,ring) ||
                    !compose(&recipes[n++],m,3,lap,slot,ring) ||
                    !compose(&recipes[n++],m,3+lap,lap,slot,ring)) return 0;
            }
        }
    }
    gx_profile_ready = n == 62;
    return gx_profile_ready;
}
#else
int gx_robot_init(const GxRobot *m) {
    (void)m;
    gx_profile_ready = 1;
    return 1;
}
#endif
