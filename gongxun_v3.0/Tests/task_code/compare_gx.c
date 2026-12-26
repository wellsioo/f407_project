/* 可选测试。仅此程序链接同级 GX407_Control 的 gx_task.c。
 * 让 v2 按真实编排发出动作，在视觉确认落位及完成收臂时推进旧工程，
 * 逐件比较双方的盘位、加工环、上下层占用和转场权限。 */
#include "gx_task.h"
#include "rehearsal.h"
#include "valid_codes.h"
#include <stdio.h>
#include <stdlib.h>

enum { GX_PICK = 1, GX_PLACE, GX_RETRIEVE, GX_STORE, GX_STACK, GX_RETRACT };

static unsigned rounds, moves, retracts;
static RaceConfig config;

static void require(int ok, const Race *r, const GxTask *gx, const char *reason)
{
    if (ok) return;
    fprintf(stderr, "FAIL zone=%ld code=%s segment=%s item=%u gx_completed=%u: %s\n",
            (long)r->cfg->zone, r->match.code, Match_StageName(r->segment),
            (unsigned)r->item, (unsigned)gx->completed, reason);
    exit(EXIT_FAILURE);
}

static unsigned occupied(const uint8_t slots[3])
{
    unsigned i, bits = 0;
    for (i = 0; i < 3; ++i) if (slots[i]) bits |= 1U << i;
    return bits;
}

static void submit(const Race *r, GxTask *gx, unsigned op, unsigned slot, unsigned ring)
{
    const Inventory *a = &r->match.actual;
    GxTask next;
    /* 旧版的到站步骤 1/6/14 隐含在下一条指令里。 */
    unsigned step = gx->completed + 1U + (unsigned)gx_task_can_drive(gx);
    uint16_t location = (uint16_t)((ring << 8) | slot);
    uint16_t operation = (uint16_t)((r->batch << 8) | op);
    require(gx_task_preview(gx, (uint16_t)step, location, operation, &next),
            r, gx, "gx_task_preview rejected action");
    *gx = next;
    require(gx->slots == occupied(a->tray) && gx->process == occupied(a->process) &&
            gx->base == occupied(a->base) && gx->stack == occupied(a->top),
            r, gx, "inventory mismatch");
    require(gx_task_can_drive(gx) == (op == GX_RETRACT), r, gx, "drive interlock");
}

static void transfer(const Race *r, GxTask *gx)
{
    const Transfer *t = &r->transfer;
    switch (r->segment) {
    case LOAD_RAW:
        submit(r, gx, GX_PICK, t->destination.slot, 0);
        break;
    case LOAD_PROCESS:
        submit(r, gx, GX_RETRIEVE, t->destination.slot, t->source.slot);
        break;
    case UNLOAD_PROCESS:
    case PLACE_BASE:
    case PLACE_TOP: {
        unsigned op = r->segment == UNLOAD_PROCESS ? GX_PLACE :
                      (r->segment == PLACE_BASE ? GX_STORE : GX_STACK);
        submit(r, gx, op, t->source.slot, t->destination.slot);
        break;
    }
    default:
        require(0, r, gx, "unexpected transfer");
    }
    ++moves;
}

static void replay(const char *code)
{
    Race race;
    RaceReply reply;
    Rehearsal mock;
    GxTask gx = {0};
    uint32_t now = 0;
    assert(Rehearsal_Init(&mock, code, CENTER_POST));
    assert(Race_Begin(&race, &config, now, 0, NULL));
    while (race.state == RACE_RUNNING) {
        const RaceOrder *order = Race_Next(&race, now);
        if (order) {
            ActionType type = order->action.type;
            if (type == DRIVE_LINE) {
                require(gx_task_can_drive(&gx) && Match_CanDrive(&race.match),
                        &race, &gx, "driving without clearance");
            } else if (type == UPDATE_DISPLAY && race.verified) {
                /* v2 已验证落位，后续缩臂和离站回转也应在刷新前完成。 */
                if (Match_CanDrive(&race.match)) {
                    require(!race.holding && race.parked[ARM_ROTATE] &&
                            race.parked[ARM_LIFT] && race.parked[ARM_REACH],
                            &race, &gx, "arm not parked");
                    submit(&race, &gx, GX_RETRACT, 0, 0);
                    ++retracts;
                }
                require(gx_task_can_drive(&gx) == Match_CanDrive(&race.match),
                        &race, &gx, "departure permission differs");
            }
            Rehearsal_Respond(&mock, order, &reply);
            require(Race_Reply(&race, &reply, now), &race, &gx, "feedback rejected");
            if (type == VERIFY_DROP && race.verified) transfer(&race, &gx);
        }
        now += 25;
    }
    require(race.state == RACE_DONE && gx.completed == 36 &&
            race.match.actual.picked == 12 && race.match.actual.placed == 12 &&
            !memcmp(race.match.actual.base, race.match.actual.top, 3),
            &race, &gx, race.error ? race.error : "end state");
    ++rounds;
}

int main(void)
{
    RaceConfig_Default(&config);
    for (config.zone = 1; config.zone <= 2; ++config.zone) {
        check_all_permutations(replay);
        printf("PASS zone %ld: 25920 codes against GX407_Control\n", (long)config.zone);
        fflush(stdout);
    }
    assert(rounds == 51840 && moves == 24 * rounds && retracts == 6 * rounds);
    printf("PASS %u rounds / %u verified transfers / %u departures after retraction\n",
           rounds, moves, retracts);
    return 0;
}
