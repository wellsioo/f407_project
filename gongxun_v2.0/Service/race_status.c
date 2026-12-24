#include "race_status.h"
#include "fault_log.h"
#include <stdio.h>

void RaceStatus_Format(char out[RACE_LINE_SIZE], const Race *r, const char *mode)
{
    static const char *const states[] = {"idle", "running", "done", "fault"};
    const Match *m = &r->match;
    const Transfer *t = &r->transfer;
    const char *action = r->order.ticket ? Recipe_Name(r->order.action.type) : "-";
    bool transfer = r->segment == LOAD_RAW || r->segment == UNLOAD_PROCESS ||
                    r->segment == LOAD_PROCESS || r->segment == PLACE_BASE ||
                    r->segment == PLACE_TOP;
    unsigned item = transfer ? (unsigned)r->item : 0U;
    char err_code[5];
    int n;
    Fault_Code(r->error, err_code);
    if (r->offline_drive) {
        /* 空场不报物料和障碍详情，给双传感器坐标、控制位置和航点留足空间。 */
        n = snprintf(out,RACE_LINE_SIZE,
            "RACE mode=%s state=%s stage=%s batch=%u item=0 action=%s pick=0 put=0 "
            "ms=%lu error=%s x=%ld y=%ld err_code=%s",
            mode,states[r->state],Match_StageName(r->segment),(unsigned)r->batch,action,
            (unsigned long)r->elapsed,r->error ? r->error : "-",
            (long)r->position.x,(long)r->position.y,err_code);
    } else n = snprintf(out, RACE_LINE_SIZE,
        "RACE mode=%s state=%s stage=%s batch=%u item=%u action=%s color=%u "
        "from=%s%u to=%s%u pick=%u put=%u ms=%lu code=%s error=%s x=%ld y=%ld posts=%u "
        "err_code=%s tol=%u warn=%s",
        mode, states[r->state], Match_StageName(r->segment), (unsigned)r->batch,
        item, action, transfer ? (unsigned)t->color : 0U,
        transfer ? Match_PlaceName(t->source.place) : "-", transfer ? (unsigned)t->source.slot : 0U,
        transfer ? Match_PlaceName(t->destination.place) : "-", transfer ? (unsigned)t->destination.slot : 0U,
        (unsigned)m->actual.picked, (unsigned)m->actual.placed, (unsigned long)r->elapsed,
        m->code[0] ? m->code : "-", r->error ? r->error : "-",
        (long)r->position.x, (long)r->position.y, (unsigned)r->map.count,
        err_code, (unsigned)r->tolerated, r->last_warn ? r->last_warn : "-");
    if (n < 0 || n >= (int)RACE_LINE_SIZE)
        snprintf(out, RACE_LINE_SIZE, "ERR RACE status_length");
}

/* One complete map per line. Two 12-bit millimetre coordinates per post
 * keep all 24 centres within the console's 320-byte line limit. */
void RaceStatus_Field(char out[RACE_LINE_SIZE], const Race *r, const char *mode,
                      FieldPoint centre, int32_t yaw_md, bool fresh, uint32_t now)
{
    static const char *const states[] = {"idle", "running", "done", "fault"};
    unsigned i;
    int used = snprintf(out,RACE_LINE_SIZE,
        "FIELD mode=%s state=%s run=%lu t=%lu zone=%ld x=%ld y=%ld yaw_md=%ld imu=%u n=%u p=",
        mode,states[r->state],(unsigned long)r->started,(unsigned long)now,(long)r->cfg->zone,
        (long)centre.x,(long)centre.y,(long)yaw_md,(unsigned)fresh,(unsigned)r->map.count);
    if (used < 0 || r->map.count > MAX_POSTS || used+6*(int)r->map.count+2 >= (int)RACE_LINE_SIZE) {
        out[0] = 0;
        return;
    }
    if (!r->map.count) { out[used++] = '-'; out[used] = 0; }
    for (i=0; i<r->map.count; ++i) {
        FieldPoint p = r->map.post[i];
        if (p.x<0 || p.x>2400 || p.y<0 || p.y>2400) { out[0]=0; return; }
        snprintf(out+used,7,"%03X%03X",(unsigned)p.x,(unsigned)p.y);
        used += 6;
    }
}

void RaceStatus_Sight(char out[RACE_LINE_SIZE], const Sight *s, unsigned needed)
{
    const Action *a = &s->target;
    const Observation *img = &s->image;
    snprintf(out, RACE_LINE_SIZE,
        "SIGHT action=%s place=%s%u want=%u got=%u slot=%u dx=%d dy=%d "
        "frame=%lu age=%lu confidence=%u stable=%u good=%u need=%u reason=%s",
        Recipe_Name(a->type), Match_PlaceName(a->where.place), (unsigned)a->where.slot,
        (unsigned)a->color, (unsigned)img->color, (unsigned)img->slot, (int)img->dx, (int)img->dy,
        (unsigned long)img->frame, (unsigned long)img->age_ms, (unsigned)img->confidence,
        (unsigned)img->stable, (unsigned)s->consecutive, needed, s->result);
}
