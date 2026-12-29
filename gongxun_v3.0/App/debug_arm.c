#include "debug_arm.h"
#include "debug_race.h"
#include "console.h"
#include "motor_bus.h"
#include "axis_pack.h"
#include "race_config.h"
#include "robot_config.h"
#include <stdio.h>
#include <string.h>

bool DebugArm_Parse(unsigned argc, char **v, ArmRequest *r)
{
    uint32_t id, rpm, steps;
    if (argc < 3U || !Console_Number(v[1], 7U, &id) || id < 5U) return false;
    r->id = (uint8_t)id;
    if (argc == 3U) {
        if (!strcmp(v[2],"read")) r->action = ARM_READ;
        else if (Axes_Road() && !strcmp(v[2],"datum")) {
            r->action=ARM_READ;
            r->read_absolute=true;
        }
        else if (!strcmp(v[2],"zero")) r->action = ARM_ZERO;
        else if (!strcmp(v[2],"clear")) r->action = ARM_CLEAR;
        else return false;
        return true;
    }
    if (argc == 5U) {
        if (!Console_Number(v[4], Axes_Road() ? 300U : ARM_MAX_RPM, &rpm)) return false;
        r->rpm = (uint16_t)rpm;
    }
    if (argc == 5U && !strcmp(v[2],"target")) {
        const char *p = v[3];
        bool negative = *p == '-';
        if (negative || *p == '+') ++p;
        if (rpm < ARM_MIN_RPM || !Console_Number(p,100000U,&steps)) return false;
        r->action = ARM_TARGET;
        r->target = negative ? -(int32_t)steps : (int32_t)steps;
        return true;
    }
    if (argc==5U && !strcmp(v[2],"teach")) {
        if (id!=6 || rpm!=ARM_MIN_RPM || (*v[3]!='+' && *v[3]!='-') ||
            !Console_Number(v[3]+1,128U,&steps) || !steps) return false;
        r->action=ARM_JOG;
        r->station_jog=true;
        r->pulses=*v[3]=='-' ? -(int16_t)steps : (int16_t)steps;
        return true;
    }
    if (argc == 5U && !strcmp(v[2],"run")) {
        if ((*v[3] != '+' && *v[3] != '-') || v[3][1] != '\0') return false;
        r->action = ARM_RUN;
        r->pulses = *v[3] == '-' ? -1 : 1;
    } else if (argc == 5U && !strcmp(v[2],"jog")) {
        if ((*v[3] != '+' && *v[3] != '-') ||
            !Console_Number(v[3]+1, ARM_JOG_MAX_PULSES, &steps)) return false;
        r->action = ARM_JOG;
        r->pulses = *v[3] == '-' ? -(int16_t)steps : (int16_t)steps;
    } else {
        if (argc == 4U && !strcmp(v[2],"mark")) r->action = ARM_MARK;
        else if (argc == 5U && !strcmp(v[2],"goto")) r->action = ARM_GOTO;
        else return false;
        if (!strcmp(v[3],"a")) r->point = 1U;
        else if (!strcmp(v[3],"b")) r->point = 2U;
        else if (strcmp(v[3],"0")) return false;
    }
    if (Axes_Road() && Arm_IsMotion(r)) DebugRace_BoundArm(r);
    return Arm_Valid(r);
}

void DebugArm_Command(unsigned argc, char **v, uint32_t now)
{
    ArmRequest r = {.action = ARM_READ};
    if (!DebugArm_Parse(argc, v, &r)) {
        Console_Print("ERR ARM id=%u reason=args\r\n", (unsigned)r.id);
        return;
    }
    if (!r.manual) DebugRace_BoundArm(&r);
    if (r.manual && r.manual->road_mode && r.rpm > r.manual->axis[r.id-5].rpm) {
        Console_Print("ERR ARM id=%u reason=speed max=%ld\r\n",r.id,(long)r.manual->axis[r.id-5].rpm);
        return;
    }
    if (r.station_jog && (!r.manual || !Arm_Valid(&r))) {
        Console_Print("ERR ARM id=6 reason=profile\r\n");
        return;
    }
    /* 底座短点动用于示教微调，大行程仍用操作者设定的速度。 */
    if (!Axes_Road() && r.id == 5U && r.action == ARM_JOG && r.pulses >= -32 && r.pulses <= 32 && r.rpm > 10U)
        r.rpm = 10U;
    if (Arm_IsMotion(&r) && !r.manual) {
        /* 首次装配还没有相对零点，不能保证连续行程。只允许低速找标记。 */
        if (r.action != ARM_JOG || r.pulses < -32 || r.pulses > 32) {
            Console_Print("ERR ARM id=%u reason=profile\r\n",(unsigned)r.id);
            return;
        }
        r.rpm = ARM_MIN_RPM;
    }
    if (r.action == ARM_TARGET && (r.target < r.lower || r.target > r.upper)) {
        Console_Print("ERR ARM id=%u reason=range lo=%ld hi=%ld target=%ld\r\n",
                      (unsigned)r.id,(long)r.lower,(long)r.upper,(long)r.target);
        return;
    }
    if (!MotorBus_Arm(&r, now))
        Console_Print("ERR ARM id=%u reason=busy\r\n", (unsigned)r.id);
}

static void value(char *str, unsigned valid, int32_t n)
{
    if (valid) (void)snprintf(str, 13U, "%ld", (long)n);
    else strcpy(str, "NA");
}

void DebugArm_Report(const ArmReport *r)
{
    static const char *const states[] = {"read","zero","mark","clear","done","done","done","done"};
    const ArmSample *s = &r->sample;
    char rel[13], a[13], b[13], absolute[13], current[13];
    value(absolute,r->has_absolute,(int32_t)(((uint64_t)r->absolute*360000U+32768U)/65536U));
    value(current,Axes_Monitor(),r->phase_ma);
    if (r->error != ARM_OK) {
        if (r->has_limits)
            Console_Print("ERR ARM id=%u reason=%s rel=%ld lo=%ld hi=%ld target=%ld refused=%u\r\n",
                          (unsigned)r->id,Arm_ErrorName(r->error),(long)r->relative,
                          (long)r->lo,(long)r->hi,(long)r->target,
                          (unsigned)(r->error==ARM_COLLISION || r->error==ARM_LOW_LIFT));
        else Console_Print("ERR ARM id=%u reason=%s\r\n", (unsigned)r->id, Arm_ErrorName(r->error));
    } else if (r->action == ARM_CLEAR) {
        Console_Print("ARM id=%u state=clear\r\n", (unsigned)r->id);
    } else {
        value(rel, r->valid & 1U, r->relative);
        value(a, r->valid & 2U, r->a);
        value(b, r->valid & 4U, r->b);
        Console_Print("ARM id=%u state=%s pos=%ld rpm=%d flags=%u micro=%u ppr=%lu "
                      "rel=%s a=%s b=%s response=%u options=%u pulse_mode=%u abs_md=%s ma=%s\r\n",
                      (unsigned)r->id, r->moving ? "moving" : states[r->action],
                      (long)s->position, (int)s->rpm, (unsigned)s->flags,
                      (unsigned)s->microsteps, (unsigned long)s->ppr,
                      rel, a, b, (unsigned)s->response, (unsigned)s->options,
                      (unsigned)s->pulse_mode,absolute,current);
    }
}
