#include "rehearsal.h"
#include "race_status.h"
#include "board.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

void Board_FaultSave(const uint32_t words[4]) { (void)words; }
bool Board_FaultLoad(uint32_t words[4]) { (void)words; return false; }
void Board_FaultClear(void) {}

static const char example[] = "156+123+516+231";
static RaceConfig cfg;

static void configuration(void)
{
    RaceConfig c;
    unsigned i, j;
    RaceConfig_Default(&cfg);
    assert(!RaceConfig_Check(&cfg));
    /* 实车按插座编号 1→PB4、2→PB5、3→PB6，4→PB7 预留。 */
    assert(cfg.servo[CLAW].port == 2);
    assert(cfg.servo[SCANNER].port == 1);
    assert(cfg.servo[TRAY].port == 3);
    assert(sizeof(cfg) == race_field_count * sizeof(int32_t));
    for (i = 0; i < race_field_count; ++i) {
        const RaceField *f = &race_fields[i];
        assert(RaceConfig_Find(f->key) == f);
        assert(RaceConfig_Get(&cfg, f) == f->initial);
        assert(!RaceConfig_Set(&cfg, f, f->min-1) && !RaceConfig_Set(&cfg, f, f->max+1));
        for (j = 0; j < i; ++j) assert(f->offset != race_fields[j].offset);
    }
    c = cfg;
    c.pose[STACK_1].lift = c.pose[STORE_1].lift;
    assert(RaceConfig_Check(&c) && RaceConfig_Hash(&c) != RaceConfig_Hash(&cfg));
    c = cfg;
    c.servo[TRAY].port = c.servo[CLAW].port;
    assert(RaceConfig_Check(&c));
    c = cfg;
    c.axis[ARM_REACH].max = 10;
    assert(RaceConfig_Check(&c));
    c = cfg;
    c.dock[DOCK_QR].y = 1234;
    assert(RaceConfig_Check(&c));
    c = cfg;
    assert(c.screen_port == 4);
    c.screen_port = 5;
    assert(!strcmp(RaceConfig_Check(&c), "screen_port"));
    c.screen_port = 1;
    assert(!strcmp(RaceConfig_Check(&c), "screen_port"));
    c = cfg;
    c.tray_us[1] = c.tray_us[0];
    assert(!strcmp(RaceConfig_Check(&c), "tray_duplicate"));
    c = cfg;
    c.pose[PROCESS_1] = c.pose[PROCESS_2];
    assert(!strcmp(RaceConfig_Check(&c), "process_duplicate"));
    c = cfg;
    c.servo[TRAY].port = c.servo[SCANNER].port = 0;
    assert(!strcmp(RaceConfig_Check(&c), "tray_fixed"));
    c.pose[TRAY_1].rotate = -400;
    c.pose[TRAY_3].rotate = 400;
    assert(!RaceConfig_Check(&c));
}

static void exercise(unsigned zone, unsigned scene, unsigned trial)
{
    Rehearsal s;
    Race r;
    RaceReply reply;
    uint32_t tick = UINT32_MAX - 250;
    int32_t arm[3] = {0};
    unsigned shows = 0, drives = 0, commands = 0;
    char line[RACE_LINE_SIZE];
    cfg.zone = (int32_t)zone;
    assert(Rehearsal_Init(&s, example, scene));
    assert(Race_Begin(&r, &cfg, tick, trial, example));
    while (r.state == RACE_RUNNING) {
        const RaceOrder *o = Race_Next(&r, tick);
        if (o) {
            const Action *a = &o->action;
            uint32_t ticket = o->ticket;
            assert(++commands < 5000U);
            assert(Race_Next(&r, tick)->ticket == ticket);
            RaceStatus_Format(line, &r, "dry");
            assert(strstr(line, "RACE mode=dry") && strlen(line) < RACE_LINE_SIZE);
            if (a->type == DRIVE_LINE) {
                assert(!r.holding && arm[ARM_LIFT] == cfg.safe_lift);
                assert(arm[ARM_REACH] == cfg.folded_reach && arm[ARM_ROTATE] == cfg.folded_rotate);
                assert((r.position.x == a->end.x) != (r.position.y == a->end.y));
                ++drives;
            } else if (a->type == MOVE_AXIS) {
                if (a->channel == ARM_ROTATE) assert(arm[ARM_REACH] == cfg.folded_reach);
                if (a->channel != ARM_LIFT) assert(arm[ARM_LIFT] == cfg.safe_lift);
                arm[a->channel] = a->value;
            } else if (a->type == UPDATE_DISPLAY) ++shows;
            Rehearsal_Respond(&s, o, &reply);
            --reply.ticket;
            assert(!Race_Reply(&r, &reply, tick) && r.pending);
            ++reply.ticket;
            assert(Race_Reply(&r, &reply, tick));
            assert(!Race_Reply(&r, &reply, tick));
        }
        tick += 25;
    }
    if (scene == BLOCKED_FIELD) {
        assert(r.state == RACE_FAULT && !strcmp(r.error, "no_route") && !drives);
    } else if (scene == FROZEN_CAMERA) {
        assert(r.state == RACE_FAULT && !strcmp(r.error, "vision_timeout"));
        assert(!r.match.actual.picked && !r.holding);
    } else if (trial) {
        assert(!drives && r.state == RACE_DONE);
        assert(r.match.actual.picked + r.match.actual.placed == 1);
    } else {
        FieldPoint home = Route_Home(&cfg);
        assert(r.state == RACE_DONE && drives >= 8 && shows == 26);
        assert(home.x == r.position.x && home.y == r.position.y);
        assert(r.match.actual.picked == 12 && r.match.actual.placed == 12);
        assert(!memcmp(r.match.actual.base, "\1\5\6", 3));
        assert(!memcmp(r.match.actual.base, r.match.actual.top, 3));
    }
}

static void scan_and_correction(void)
{
    Race r;
    RaceReply reply;
    Rehearsal s;
    uint32_t now = 0;
    bool searched = false, corrected = false, blocked = false;
    assert(Race_Begin(&r, &cfg, 0, 0, NULL));
    assert(Rehearsal_Init(&s, example, 0));
    while (r.state == RACE_RUNNING) {
        const RaceOrder *o = Race_Next(&r, now);
        assert(now < 90000);
        if (o) {
            Rehearsal_Respond(&s, o, &reply);
            if (o->action.type == SCAN_CODE && !searched) {
                reply.code[0] = '0';
                assert(!Race_Reply(&r, &reply, now));
                now += cfg.vision_ms;
                assert(!Race_Next(&r, now));
                searched = true;
                continue;
            }
            if (o->action.type == AIM && !corrected) {
                reply.image.dx = 16;
                corrected = true;
            } else if (o->action.type == VERIFY_DROP && !blocked) {
                reply.image.color = 6;
                blocked = true;
                assert(r.match.actual.picked == 0);
            }
            assert(Race_Reply(&r, &reply, now));
        }
        now += 20;
    }
    assert(searched && corrected && blocked && r.state == RACE_DONE);
}

static void check_view_only(void)
{
    static const char *const reasons[] = {"old","stale","confidence","color","slot","unstable","offset","ok"};
    Race r;
    RaceReply reply;
    unsigned n,v,i;
    Rehearsal sim;
    assert(Rehearsal_Init(&sim,example,0));
    for (n=1; n<=24; ++n) for (v=0; v<3; ++v) {
        assert(Race_BeginObservation(&r,&cfg,0,n,example,(LookAt)v));
        for (i=0; i<10; ++i) {
            const RaceOrder *o = Race_Next(&r,i*50);
            assert(o && (o->action.type == AIM || o->action.type == CHECK_SLOT ||
                         o->action.type == VERIFY_DROP));
            Rehearsal_Respond(&sim,o,&reply);
            if (i == 1) --reply.image.frame;
            if (i == 2) reply.image.age_ms = cfg.age_ms+1;
            if (i == 3) reply.image.confidence = 1;
            if (i == 4) reply.image.color = 7;
            if (i == 5) reply.image.slot = 0;
            if (i == 6) reply.image.stable = false;
            if (i == 7) reply.image.dx = -8000;
            assert(Race_Reply(&r,&reply,i*50+1));
            if (i && i<=8) assert(!strcmp(r.sight.result,reasons[i-1]));
            assert(!r.align.correcting && !r.align.retries && !r.holding);
        }
        assert(!Race_Next(&r,15000) && r.state==RACE_DONE);
        assert(!r.match.actual.picked && !r.match.actual.placed);
    }
}

static void failures(void)
{
    Race r;
    RaceReply reply;
    Rehearsal s;
    uint32_t now = 0;
    assert(Rehearsal_Init(&s, example, 0));
    assert(Race_Begin(&r, &cfg, 0, 1, example));
    while (r.state == RACE_RUNNING) {
        const RaceOrder *o = Race_Next(&r, now);
        assert(o);
        Rehearsal_Respond(&s, o, &reply);
        if (o->action.type == AIM) reply.image.dx = 1800;
        assert(Race_Reply(&r, &reply, now));
        now += 10;
    }
    assert(!strcmp(r.error, "vision_limit") && !r.match.actual.picked);
    assert(Race_Begin(&r, &cfg, 0, 0, NULL));
    assert(!Race_Next(&r, 180000) && !strcmp(r.error, "round_timeout"));
    assert(Race_Begin(&r, &cfg, 0, 0, NULL));
    assert(Race_Next(&r, 0));
    assert(!Race_Next(&r, 1700) && !strcmp(r.error, "action_timeout"));
    assert(!Race_Begin(&r, &cfg, 0, 25, example));
}

static void check_v2_features(void)
{
    Race r;
    RaceReply reply;
    Rehearsal s;
    RaceConfig c;
    uint32_t now = 0;
    unsigned drives = 0, arms = 0, servos = 0, visions = 0, shows = 0;

    /* 1) 比赛容错模式：冻结视觉、视觉超限、屏故障、收尾保底回家均不停车。 */
    RaceConfig_Default(&c);
    c.tolerant_mode = 1;
    c.endgame_ms = 0;
    assert(Rehearsal_Init(&s, example, 0));
    assert(Race_Begin(&r, &c, 0, 0, NULL));
    while (r.state == RACE_RUNNING && now < 200000U) {
        const RaceOrder *o = Race_Next(&r, now);
        if (o) {
            Rehearsal_Respond(&s, o, &reply);
            if (o->action.type == VERIFY_DROP) {
                now += (uint32_t)c.vision_ms;
                assert(Race_Next(&r, now) != NULL || r.state == RACE_RUNNING);
                continue;
            }
            if (o->action.type == UPDATE_DISPLAY) reply.error = "screen_timeout";
            if (o->action.type == AIM && r.segment == UNLOAD_PROCESS) reply.image.dx = 1800;
            assert(Race_Reply(&r, &reply, now));
        }
        now += 20;
    }
    assert(r.state == RACE_DONE && r.tolerated > 0);
    assert(r.match.actual.picked == 12 && r.match.actual.placed == 12);

    /* 2) endgame_ms 保底回家：剩余时间不足时直接收臂回启停区。 */
    RaceConfig_Default(&c);
    c.tolerant_mode = 1;
    c.endgame_ms = 39000;
    c.round_ms = 40000;
    now = 0;
    assert(Rehearsal_Init(&s, example, 0));
    assert(Race_Begin(&r, &c, 0, 0, NULL));
    while (r.state == RACE_RUNNING && now < 180000U) {
        const RaceOrder *o = Race_Next(&r, now);
        if (o) {
            Rehearsal_Respond(&s, o, &reply);
            assert(Race_Reply(&r, &reply, now));
        }
        now += 50;
    }
    assert(r.state == RACE_DONE && r.endgame_home);
    assert(r.position.x == Route_Home(&c).x && r.position.y == Route_Home(&c).y);

    /* 3) 纯底盘巡航：零机械臂/零舵机动作走完全程。 */
    RaceConfig_Default(&c);
    c.chassis_only = 1;
    now = 0;
    assert(Rehearsal_Init(&s, example, 0));
    assert(Race_Begin(&r, &c, 0, 0, NULL));
    while (r.state == RACE_RUNNING && now < 180000U) {
        const RaceOrder *o = Race_Next(&r, now);
        if (o) {
            if (o->action.type == DRIVE_LINE) ++drives;
            if (o->action.type == MOVE_AXIS || o->action.type == READ_AXIS) ++arms;
            if (o->action.type == SET_SERVO) ++servos;
            Rehearsal_Respond(&s, o, &reply);
            assert(Race_Reply(&r, &reply, now));
        }
        now += 25;
    }
    assert(r.state == RACE_DONE && drives >= 8 && arms == 0 && servos == 0);
    assert(r.match.actual.picked == 12 && r.match.actual.placed == 12);

    /* 4) 无视觉单件盲测：零视觉、零刷屏完成单件搬运。 */
    RaceConfig_Default(&c);
    now = 0;
    assert(Race_BeginBlind(&r, &c, 0, 1, example));
    while (r.state == RACE_RUNNING && now < 30000U) {
        const RaceOrder *o = Race_Next(&r, now);
        if (o) {
            if (o->action.type == AIM || o->action.type == CHECK_SLOT || o->action.type == VERIFY_DROP)
                ++visions;
            if (o->action.type == UPDATE_DISPLAY) ++shows;
            Rehearsal_Respond(&s, o, &reply);
            assert(Race_Reply(&r, &reply, now));
        }
        now += 25;
    }
    assert(r.state == RACE_DONE && visions == 0 && shows == 0);
}

static void check_offline_route(void)
{
    static const MatchStage expected[] = {
        GO_QR, GO_RAW, GO_PROCESS, GO_STORE, GO_RAW, GO_PROCESS, GO_STORE, RETURN_HOME
    };
    RaceConfig c;
    Race r;
    int zone;
    RaceConfig_Default(&c);
    /* Raw arm poses need not satisfy the full material-handling configuration yet. */
    c.pose[RAW_POSE].lift = c.safe_lift;
    assert(RaceConfig_Check(&c));
    for (zone=1;zone<=2;++zone) {
        unsigned reached = 0, turns = 0;
        uint32_t now = 0;
        c.zone = zone;
        assert(Race_BeginChassis(&r, &c, now));
        /* 第二组跨越正式比赛总限时，但每个动作仍在自己的时限内完成。 */
        if (zone==2) now=179950U;
        while (r.state == RACE_RUNNING && now < 190000U) {
            const RaceOrder *order = Race_Next(&r, now);
            if (order) {
                RaceReply reply = {.ticket = order->ticket};
                assert(reached < sizeof(expected)/sizeof(expected[0]) && r.segment == expected[reached]);
                if (order->action.type == TURN_TO) {
                    assert(r.heading_deg != order->action.value);
                    assert(Route_TurnClear(&c,r.position));
                    assert(r.leg > 0 && r.leg < r.route.count);
                    ++turns;
                } else {
                    assert(order->action.type == DRIVE_LINE);
                    if (r.leg+1 == r.route.count) {
                        int target = r.segment == GO_PROCESS ? 180 : r.segment == GO_STORE ? 90 : 0;
                        assert(r.heading_deg == target);
                        ++reached;
                    }
                }
                assert(Race_Reply(&r, &reply, now));
            }
            now += 25U;
        }
        assert(r.state == RACE_DONE && reached == sizeof(expected)/sizeof(expected[0]));
        assert(turns == 6 && r.heading_deg == 0);
        if (zone==2) assert(r.elapsed>180000U);
        assert(r.position.x == Route_Home(&c).x && r.position.y == Route_Home(&c).y);
        assert(!r.match.code[0] && !r.match.actual.picked && !r.match.actual.placed);
    }
    assert(!Route_TurnClear(&c,c.dock[DOCK_PROCESS]));
    assert(!Route_TurnClear(&c,c.dock[DOCK_STORE]));
    assert(Route_TurnClear(&c,(FieldPoint){1200,1200}));
    /* 中央直道没有转身空间的短段，必须在发出电机指令之前拒绝。 */
    c.dock[DOCK_RAW] = (FieldPoint){1200,800};
    c.dock[DOCK_PROCESS] = (FieldPoint){1200,600};
    assert(Race_BeginSegment(&r,&c,0,SITE_RAW,SITE_PROCESS,false,500));
    assert(!Race_Next(&r,1) && r.state==RACE_FAULT && !strcmp(r.error,"turn_space"));
    c.dock[DOCK_QR].x = 2250;
    c.dock[DOCK_QR].y = 2250; /* Zone 1 is blocked when starting in zone 2. */
    assert(!Race_BeginChassis(&r, &c, 0) && !strcmp(r.error,"no_route"));
}

int main(void)
{
    unsigned z, n;
    configuration();
    for (z = 1; z <= 2; ++z)
        for (n = 0; n <= FROZEN_CAMERA; ++n) exercise(z, n, 0);
    for (n = 1; n <= 24; ++n) exercise(1, 0, n);
    scan_and_correction();
    check_view_only();
    failures();
    check_v2_features();
    check_offline_route();
    puts("PASS race: 2 starts, 4 maps/faults, 24 single transfers, QR recovery, vision, timeouts, v2 tolerance/blind/chassis_only");
    return 0;
}
