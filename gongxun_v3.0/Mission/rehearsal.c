#include "rehearsal.h"
#include <string.h>

bool Rehearsal_Init(Rehearsal *s, const char *code, unsigned scene)
{
    TaskCode parsed;
    if (scene > FROZEN_CAMERA || !TaskCode_Parse(code, &parsed)) return false;
    memcpy(s->code, code, sizeof(s->code));
    s->scene = (Scenario)scene;
    s->frame = 1;
    return true;
}

void Rehearsal_Respond(Rehearsal *s, const RaceOrder *order, RaceReply *reply)
{
    const Action *a = &order->action;
    memset(reply, 0, sizeof(*reply));
    reply->ticket = order->ticket;
    switch (a->type) {
    case SCAN_MAP:
        if (s->scene == CENTER_POST) {
            reply->map.count = 1;
            reply->map.post[0].x = reply->map.post[0].y = 1200;
        } else if (s->scene == BLOCKED_FIELD) {
            static const ObstacleMap blocked = {3, {{350,950}, {1200,950}, {2075,950}}};
            reply->map = blocked;
        }
        break;
    case SCAN_CODE:
        memcpy(reply->code, s->code, sizeof(reply->code));
        break;
    case AIM:
    case CHECK_SLOT:
    case VERIFY_DROP:
        if (s->scene != FROZEN_CAMERA) ++s->frame;
        reply->image.frame = s->frame;
        reply->image.confidence = 99;
        reply->image.stable = true;
        reply->image.color = a->color;
        reply->image.slot = a->where.slot;
        break;
    default:
        break;
    }
}
