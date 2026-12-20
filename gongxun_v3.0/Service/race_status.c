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
    n = snprintf(out, RACE_LINE_SIZE,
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
