#include "race_time.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

void Time_Start(TimeBudget *time, const RaceConfig *c, unsigned wait_per_piece)
{
    memset(time, 0, sizeof(*time));
    time->axis[ARM_ROTATE] = c->folded_rotate;
    time->axis[ARM_LIFT] = c->safe_lift;
    time->axis[ARM_REACH] = c->folded_reach;
    time->wait_per_piece = wait_per_piece;
}

/* 估算梯形速度曲线。小段来不及到限速时，改用三角形。
 * 每段另计指令预检、低速靠近与停车核验。未计打滑。 */
static uint32_t travel_ms(const RaceConfig *c, FieldPoint start, FieldPoint end)
{
    double mm = labs(end.x-start.x) + labs(end.y-start.y)*c->strafe_pct/100.0;
    double mm_per_second_per_rpm = 3.14159265*c->diameter_um / (60.0*c->ratio_milli);
    double distance = mm / mm_per_second_per_rpm;
    double factor = 1.0/c->ramp + 1.0/c->brake;
    double peak = sqrt(2*distance / factor);
    double cruise, seconds;
    if (peak > c->travel_rpm) peak = c->travel_rpm;
    cruise = distance - 0.5 * factor * peak * peak;
    seconds = peak*factor + cruise / peak;
    return (uint32_t)ceil(1000*seconds) + 600U;
}

/* 8N1 每字符 10 位。首次写码后只更新两个计数。
 * 容错模式下计数更新仅读回 t1/t6，其余情况查回全部六项。 */
static uint32_t display_ms(const Race *r)
{
    const Inventory *a = &r->match.actual;
    uint32_t digits = (a->picked >= 10 ? 2U : 1U) + (a->placed >= 10 ? 2U : 1U);
    uint32_t bytes = 14U;              /* sendme 和当前页号 */
    if (!r->cfg->screen_port) return 15U;
    if (r->segment == READ_QR) bytes += 4U * 19U;
    bytes += 2U * 16U + digits;         /* 写计数与 ACK */
    if (r->cfg->tolerant_mode && r->segment != READ_QR)
        bytes += 2U * 17U + digits;     /* 仅回读 t1/t6 */
    else
        bytes += 4U * 20U + 2U * 17U + digits; /* 六条 get 及字符串 */
    return 7U + (uint32_t)ceil(bytes * 10000.0 / r->cfg->screen_baud);
}

void Time_Add(TimeBudget *time, const Race *race, const Action *a)
{
    const RaceConfig *c = race->cfg;
    switch (a->type) {
    case TURN_TO: {
        /* 原地转动时轮程 = (轮距 + 轴距) / 2 × 转角弧度。另留预检及停稳时间。 */
        double rpm = fmin(c->travel_rpm, DOCK_TURN_MAX_RPM);
        double turns = abs(a->value-race->heading_deg) * (double)(c->track_um+c->base_um)
                     * c->ratio_milli / (360000.0*c->diameter_um);
        time->chassis += (uint32_t)ceil(turns*60000.0/rpm) + 800U;
        break;
    }
    case DRIVE_LINE:
        time->chassis += travel_ms(c, race->position, a->end);
        break;
    case READ_AXIS:
        time->arm += 50;
        break;
    case COMMIT_ONLY:
        time->sensing += 50;
        break;
    case MOVE_AXIS: {
        const AxisLimit *motor = &c->axis[a->channel];
        int32_t pulses = (int32_t)labs(time->axis[a->channel] - a->value);
        double travel = pulses * 60000.0 / (motor->ppr * motor->rpm);
        time->arm += (uint32_t)ceil(travel) + (pulses ? 74U : 50U);
        time->axis[a->channel] = a->value;
        break;
    }
    case SET_SERVO:
        time->servo += c->servo[a->channel].wait_ms;
        break;
    case SCAN_MAP: time->sensing += 2400; break;
    case SCAN_CODE: time->sensing += 75; break;
    case UPDATE_DISPLAY: time->sensing += display_ms(race); break;
    case AIM:
    case CHECK_SLOT:
    case VERIFY_DROP:
        /* 一次观测刚开始时额外等两帧判断静止，随后逐帧累计。 */
        if (race->align.consecutive == 0) {
            time->sensing += 2U * 34U;
            if (a->where.place == RAW) time->waiting += time->wait_per_piece;
        }
        time->sensing += 34;
        break;
    }
}

uint32_t Time_Total(const TimeBudget *t)
{
    return t->chassis + t->arm + t->servo + t->sensing + t->waiting;
}
