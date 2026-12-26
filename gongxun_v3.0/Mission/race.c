#include "race.h"
#include "vision_gate.h"
#include <string.h>
#include <stdlib.h>

/* 本文件只编排动作和判定结果。串口、定时器、模拟器均在外层。 */
static uint32_t next_ticket;

void Race_Fail(Race *r, const char *reason)
{
    if (r->state != RACE_RUNNING) return;
    r->state = RACE_FAULT;
    r->pending = false;
    r->error = reason;
}

void Race_NoteWarning(Race *r, const char *warn)
{
    if (r->tolerated < 255U) ++r->tolerated;
    r->last_warn = warn;
}

static void begin(Race *r, const RaceConfig *c, uint32_t now)
{
    memset(r, 0, sizeof(*r));
    r->state = RACE_RUNNING;
    r->cfg = c;
    r->started = now;
    r->position = Route_Home(c);
    Match_Start(&r->match);
}

bool Race_Begin(Race *r, const RaceConfig *c, uint32_t now,
                unsigned number, const char *code)
{
    const char *error = RaceConfig_Check(c);
    begin(r, c, now);
    if (c->chassis_only && !number)
        r->parked[ARM_ROTATE] = r->parked[ARM_LIFT] = r->parked[ARM_REACH] = true;
    if (error) Race_Fail(r, error);
    else if (number) {
        if (!Match_Trial(&r->match, code, number)) Race_Fail(r, "trial");
        else r->trial_check = true;
    }
    return r->state == RACE_RUNNING;
}

bool Race_BeginChassis(Race *r, const RaceConfig *c, uint32_t now)
{
    const char *error = RaceConfig_CheckRoute(c);
    begin(r, c, now);
    r->offline_drive = true;
    if (error) Race_Fail(r, error);
    else if (!Route_AllReachable(c, &r->map)) Race_Fail(r, "no_route");
    return r->state == RACE_RUNNING;
}

static FieldPoint site_position(const RaceConfig *c, TestSite site)
{
    return site <= SITE_HOME2 ? Route_Home(c) : c->dock[site-SITE_QR];
}

/* 左侧机械臂朝向操作区。扫码用车头，启停区和原料区也都保持车头朝 +X。 */
static int station_heading(MatchStage stage)
{
    if (stage == GO_PROCESS) return 180; /* 车左朝 -Y */
    if (stage == GO_STORE) return 90;    /* 车左朝 -X */
    return 0;
}

static const MatchStage site_stage[] = {
    CHECK_ROBOT, RETURN_HOME, RETURN_HOME, GO_QR, GO_RAW, GO_PROCESS, GO_STORE
};

bool Race_BeginSegment(Race *r, const RaceConfig *c, uint32_t now, TestSite from,
                       TestSite to, bool advance, unsigned step_mm)
{
    const char *error = RaceConfig_CheckRoute(c);
    begin(r,c,now);
    r->offline_drive = true;
    if (error || from < SITE_HOME1 || from > SITE_STORE || to < SITE_HOME1 || to > SITE_STORE ||
        from == to || (from <= SITE_HOME2 && (int)from != c->zone) ||
        (to <= SITE_HOME2 && (int)to != c->zone) || step_mm < 25U) {
        Race_Fail(r,error ? error : "trial");
        return false;
    }
    r->position = site_position(c,from);
    r->heading_deg = station_heading(site_stage[from]);
    r->test_target = to;
    r->test_step_mm = step_mm;
    if (advance)
        r->test_next = to <= SITE_HOME2 ? SITE_QR :
                       to == SITE_STORE ? (TestSite)c->zone : (TestSite)(to+1);
    return true;
}

bool Race_BeginBlind(Race *r, const RaceConfig *c, uint32_t now,
                     unsigned number, const char *code)
{
    if (!number || !Race_Begin(r, c, now, number, code)) {
        if (r->state == RACE_RUNNING) Race_Fail(r, "trial");
        return false;
    }
    r->blind_trial = true;
    return true;
}

/* 校准请求只生成一个指定的 WATCH，重复观察 15 秒。
 * 既不产生动作序列，也不修改抓放结果、零点或纠偏参数。 */
bool Race_BeginObservation(Race *r, const RaceConfig *c, uint32_t now,
                           unsigned transfer, const char *code, LookAt view)
{
    /* 只读观察没有轴动作，可在其他点位尚未示教时校相机。 */
    begin(r,c,now);
    const char *error=RaceConfig_CheckBench(c);
    if (error) { Race_Fail(r,error); return false; }
    if (!transfer || (unsigned)view > LOOK_DROP || !Match_Trial(&r->match,code,transfer) ||
        !Match_Transfer(&r->match, &r->transfer)) {
        Race_Fail(r, "trial");
        return false;
    }
    r->observing = true;
    r->batch = Match_Batch(&r->match);
    r->item = (uint8_t)(r->match.item + 1U);
    r->segment = Match_Stage(&r->match);
    r->order.action = Recipe_Observation(&r->transfer, view);
    return true;
}

static bool is_image(ActionType t)
{
    return t == AIM || t == CHECK_SLOT || t == VERIFY_DROP;
}

static void plan_route(Race *r, FieldPoint destination)
{
    if (r->holding) {
        Race_Fail(r, "carrying");
        return;
    }
    if (!r->offline_drive && !Match_CanDrive(&r->match)) {
        Race_Fail(r, "inventory");
        return;
    }
    if (!r->offline_drive && (!r->parked[ARM_ROTATE] || !r->parked[ARM_LIFT] || !r->parked[ARM_REACH])) {
        Race_Fail(r, "not_folded");
        return;
    }
    if (!Route_Plan(r->cfg, &r->map, r->position, destination, &r->route)) {
        Race_Fail(r, "no_route");
        return;
    }
    if (r->offline_drive) {
        r->dock_deg = station_heading(r->segment);
        if (r->dock_deg != r->heading_deg &&
            !Route_MapPlaceTurn(r->cfg,&r->map,r->position,&r->route,&r->turn_before)) {
            Race_Fail(r,"turn_space");
            return;
        }
    }
    r->driving = true;
    r->leg = 0;
}

static bool route_stage(MatchStage stage)
{
    return stage == GO_QR || stage == GO_RAW || stage == GO_PROCESS ||
           stage == GO_STORE || stage == RETURN_HOME || stage == FINISH;
}

static void plan_segment(Race *r)
{
    const RaceConfig *c = r->cfg;
    Recipe *p = &r->recipe;
    if (r->test_target) {
        r->segment = site_stage[r->test_target];
        r->batch = 1U;
        plan_route(r,site_position(c,r->test_target));
        if (!r->route.count) Race_Fail(r,"no_route");
        return;
    }
    /* 空场底盘联调复用正式工位顺序，扫码、抓放和计数均不参与。 */
    if (r->offline_drive)
        while (!route_stage(Match_Stage(&r->match))) Match_Advance(&r->match);
    r->batch = Match_Batch(&r->match);
    r->item = (uint8_t)(r->match.item + 1U);
    r->segment = r->trial_check ? CHECK_ROBOT : Match_Stage(&r->match);
    r->index = 0;
    r->verified = false;
    Recipe_Reset(p);
    if (!r->offline_drive && !r->trial_check && !r->holding && !r->match.trial && !r->observing &&
        !r->endgame_home && c->tolerant_mode && c->endgame_ms > 0 &&
        r->segment >= GO_RAW && r->segment < RETURN_HOME &&
        r->elapsed + (uint32_t)c->endgame_ms >= (uint32_t)c->round_ms) {
        r->endgame_home = true;
        Race_NoteWarning(r, "endgame_home");
        Match_ForceReturnHome(&r->match);
        r->segment = RETURN_HOME;
    }
    switch (r->segment) {
    case CHECK_ROBOT:
        if (!c->chassis_only || r->blind_trial) Recipe_Check(p);
        break;
    case SURVEY_FIELD:
        Recipe_Scan(p, c);
        break;
    case GO_QR:
        plan_route(r, c->dock[DOCK_QR]);
        break;
    case READ_QR:
        Recipe_Add(p, SCAN_CODE);
        Recipe_Add(p, UPDATE_DISPLAY);
        break;
    case GO_RAW:     plan_route(r, c->dock[DOCK_RAW]); break;
    case GO_PROCESS: plan_route(r, c->dock[DOCK_PROCESS]); break;
    case GO_STORE:   plan_route(r, c->dock[DOCK_STORE]); break;
    case RETURN_HOME:
        if (r->offline_drive) plan_route(r, Route_Home(c));
        else if (!r->parked[ARM_ROTATE] || !r->parked[ARM_LIFT] || !r->parked[ARM_REACH]) {
            Recipe_Fold(p, c, r->parked);
        } else {
            plan_route(r, Route_Home(c));
        }
        break;
    case LOAD_RAW:
    case UNLOAD_PROCESS:
    case LOAD_PROCESS:
    case PLACE_BASE:
    case PLACE_TOP:
        if (!Match_Transfer(&r->match, &r->transfer)) {
            Race_Fail(r, "inventory");
            return;
        }
        memset(&r->align, 0, sizeof(r->align));
        if (c->chassis_only && !r->blind_trial) {
            Recipe_Add(p, COMMIT_ONLY);
            Recipe_Add(p, UPDATE_DISPLAY);
        } else if (r->blind_trial) {
            Recipe_BlindTransfer(p, c, &r->transfer, true);
            Recipe_Add(p, COMMIT_ONLY);
        } else {
            /* 加工区的放料与取回在同一个停车点完成。 */
            Recipe_Transfer(p, c, &r->transfer, c->park_each || r->match.trial ||
                            (r->item == 3 && r->segment != UNLOAD_PROCESS));
            Recipe_Add(p, UPDATE_DISPLAY);
        }
        break;
    case FINISH:
        if (r->offline_drive) {
            r->state = RACE_DONE;
            break;
        }
        if (!r->blind_trial) Recipe_Add(p, UPDATE_DISPLAY);
        r->final_display = true;
        if (r->blind_trial) {
            if (r->holding) Race_Fail(r, "incomplete");
            else r->state = RACE_DONE;
        }
        break;
    }
    if (p->overflow) Race_Fail(r, "recipe");
}

static void end_segment(Race *r)
{
    if (r->test_target) {
        r->test_target = r->test_next;
        r->test_next = SITE_NONE;
        if (!r->test_target) {
            r->state = RACE_DONE;
            r->segment = FINISH;
        }
        return;
    }
    if (r->final_display) {
        Inventory *a = &r->match.actual;
        if (r->holding || (!r->match.trial && !r->cfg->tolerant_mode && !r->endgame_home &&
                           (a->picked != 12 || a->placed != 12)))
            Race_Fail(r, "incomplete");
        else r->state = RACE_DONE;
    } else if (r->trial_check) {
        r->trial_check = false;
    } else if (r->segment == RETURN_HOME && !r->driving) {
        /* 完成折叠收臂后，下次 plan_segment 会规划回程路线。 */
    } else if (r->segment == READ_QR || r->verified) {
        /* 识码和落位的反馈已经推进了主流程。 */
    } else if (r->segment == GO_QR && r->qr_search) {
        /* 搜索换位时主流程仍停在 READ_QR。 */
    } else {
        Match_Advance(&r->match);
    }
}

/* 搜索只换停车点。无论收到多少条错误任务码，都不会重启这一轮。 */
static void search_qr(Race *r)
{
    if (!r->cfg->qr_search_mm || ++r->qr_search > 2) {
        Race_Fail(r, "qr_timeout");
        return;
    }
    r->pending = false;
    r->index = r->recipe.count;
    r->segment = GO_QR;
    {
        FieldPoint qr = r->cfg->dock[DOCK_QR];
        qr.y += r->qr_search == 1 ? r->cfg->qr_search_mm : -r->cfg->qr_search_mm;
        plan_route(r, qr);
    }
}

static bool tolerate_vision(Race *r, const Action *a, const char *warn)
{
    r->align.active = false;
    r->align.correcting = 0;
    if (a->type == AIM && warn && !strcmp(warn, "aim_nominal")) {
        /* 保留 AIM 索引，沿原纠偏路径回到示教点。收到全部到位回执才允许下降。 */
        if (r->align.rotate || r->align.reach) {
            r->align.correcting = r->align.rotate ? 3 : 1;
            r->align.rotate = r->align.reach = 0;
            Race_NoteWarning(r, warn);
            return true;
        }
    }
    if (a->type == VERIFY_DROP) {
        if (!Match_Commit(&r->match, &r->transfer)) {
            Race_Fail(r, "inventory");
            return false;
        }
        r->verified = true;
        Race_NoteWarning(r, warn ? warn : "verify_skip");
    } else if (a->type == CHECK_SLOT) {
        Race_NoteWarning(r, warn ? warn : "slot_skip");
    } else {
        Race_NoteWarning(r, warn ? warn : (a->where.place == RAW ? "raw_blind" : "aim_timeout"));
    }
    ++r->index;
    return true;
}

static bool time_left(Race *r, uint32_t now)
{
    const RaceConfig *c = r->cfg;
    r->elapsed = now - r->started;
    if (r->observing && r->elapsed >= 15000U) {
        r->state = RACE_DONE;
        r->pending = false;
        return false;
    }
    /* 空场底盘由电脑续期，计时仅用于记录。单动作超时和断联保护仍独立执行。 */
    if (!r->offline_drive && !r->observing && r->elapsed >= (uint32_t)c->round_ms)
        Race_Fail(r, "round_timeout");
    else if (r->align.active && !r->align.correcting) {
        const Action *a = &r->recipe.actions[r->index];
        int32_t limit = a->where.place == RAW ? c->seek_ms : c->vision_ms;
        if (now - r->align.started >= (uint32_t)limit) {
            if (c->tolerant_mode && !r->observing) {
                r->pending = false;
                return tolerate_vision(r, a, NULL);
            }
            Race_Fail(r, "vision_timeout");
        }
    }
    if (r->state != RACE_RUNNING) return false;
    if (r->pending && now - r->action_at >= r->duration) {
        if (r->order.action.type == SCAN_CODE) search_qr(r);
        else if (r->order.action.type == UPDATE_DISPLAY && c->tolerant_mode) {
            r->pending = false;
            Race_NoteWarning(r, "screen_skip");
            ++r->index;
            return true;
        } else Race_Fail(r, "action_timeout");
        return false;
    }
    return true;
}

static void issue(Race *r, Action a, uint32_t now)
{
    r->order.action = a;
    if (++next_ticket == 0) ++next_ticket;
    r->order.ticket = next_ticket;
    r->pending = true;
    r->action_at = now;
    switch (a.type) {
    case SCAN_MAP: r->duration = (uint32_t)r->cfg->scan_ms; break;
    case SCAN_CODE:r->duration = (uint32_t)r->cfg->vision_ms; break;
    case DRIVE_LINE: r->duration = r->offline_drive ? 29000U : 14500U; break;
    case TURN_TO: r->duration = 47000U; break;
    case MOVE_AXIS: r->duration = 12000U; break;
    case SET_SERVO: r->duration = 3000U; break;
    case COMMIT_ONLY: r->duration = 1000U; break;
    case READ_AXIS:
    case UPDATE_DISPLAY: r->duration = 1700U; break;
    default: r->duration = 22500U; break; /* 另受整段连续观测时限约束 */
    }
}

static Action correction(const Race *r, Location where)
{
    ToolPose p = r->cfg->pose[Recipe_Pose(where)];
    Action a = {.type = READ_AXIS};
    a.type = MOVE_AXIS;
    if (r->align.correcting == 3) {
        a.channel = ARM_REACH;
        a.value = r->cfg->folded_reach;
    } else if (r->align.correcting == 2) {
        a.channel = ARM_ROTATE;
        a.value = p.rotate + r->align.rotate;
    } else {
        a.channel = ARM_REACH;
        a.value = p.reach + r->align.reach;
    }
    return a;
}

static void next_action(Race *r, uint32_t now)
{
    Action a = r->recipe.actions[r->index];
    /* PWM 始终在保持。重复的张爪/换盘既不重发，也不重复等一次舵机。 */
    if (a.type == SET_SERVO && r->pulse_us[a.channel] == a.value) {
        ++r->index;
        return;
    }
    if (r->align.correcting) a = correction(r, a.where);
    else if (a.use_offset)
        a.value += a.channel == ARM_ROTATE ? r->align.rotate : r->align.reach;
    if (a.type == MOVE_AXIS && !RaceConfig_InRange(r->cfg, (ArmAxis)a.channel, a.value)) {
        Race_Fail(r, "axis_range");
        return;
    }
    if (is_image(a.type) && !r->align.active) {
        r->align.active = true;
        r->align.started = now;
    }
    issue(r, a, now);
}

const RaceOrder *Race_Next(Race *r, uint32_t now)
{
    unsigned transitions = 0;
    if (r->state != RACE_RUNNING || !time_left(r, now)) return NULL;
    if (r->observing) {
        if (!r->pending) {
            issue(r, r->order.action, now);
            r->duration = 1700U;
        }
        return &r->order;
    }
    while (r->state == RACE_RUNNING && !r->pending) {
        /* 即使配置把相邻站点设成同一坐标，也不允许任务陷入忙等。 */
        if (++transitions > 8U) {
            Race_Fail(r, "no_progress");
            break;
        }
        if (r->driving && r->heading_deg != r->dock_deg && r->leg == r->turn_before) {
            Action turn = {.type = TURN_TO, .value = r->dock_deg};
            issue(r, turn, now);
        } else if (r->driving && r->leg < r->route.count) {
            Action a = {.type = READ_AXIS};
            a.type = DRIVE_LINE;
            a.end = r->route.end[r->leg];
            /* 单段过长时沿已规划的直道分段。惯性控制受更短的单段上限约束。 */
            if (r->test_step_mm) {
                int32_t dx = a.end.x-r->position.x, dy = a.end.y-r->position.y;
                unsigned length = (unsigned)(labs(dx)+labs(dy));
                if (length > r->test_step_mm) {
                    unsigned parts = (length+r->test_step_mm-1U)/r->test_step_mm;
                    int32_t step = (int32_t)(((length/25U+parts-1U)/parts)*25U);
                    a.end.x = r->position.x + (dx>0 ? step : dx<0 ? -step : 0);
                    a.end.y = r->position.y + (dy>0 ? step : dy<0 ? -step : 0);
                }
            }
            issue(r, a, now);
        } else if (r->index < r->recipe.count) {
            next_action(r, now);
        } else {
            /* trial_check 是待执行的三轴检查，不能当作已完成的段。 */
            if (r->segment_planned) end_segment(r);
            r->driving = false;
            if (r->state == RACE_RUNNING) {
                plan_segment(r);
                r->segment_planned = true;
            }
        }
    }
    return r->pending ? &r->order : NULL;
}

static void accept_image(Race *r, const Observation *img)
{
    const Action *a = &r->order.action;
    int32_t previous = r->align.rotate;
    FrameCheck result = VisionGate_Check(&r->align, r->cfg, a, img);
    ImageDecision decision = VisionGate_Update(&r->align, r->cfg, a, img, result, r->observing);
    r->sight.ticket = r->order.ticket;
    r->sight.image = *img;
    r->sight.target = *a;
    r->sight.result = VisionGate_Name(result);
    r->sight.consecutive = decision == IMAGE_READY ?
                           (uint8_t)r->cfg->stable_frames : r->align.consecutive;
    if (r->observing) return;
    switch (decision) {
    case IMAGE_WAIT:
        return;
    case IMAGE_UNSAFE:
        if (r->cfg->tolerant_mode && a->type == AIM) {
            (void)tolerate_vision(r, a, "aim_nominal");
            return;
        }
        Race_Fail(r, "vision_limit");
        return;
    case IMAGE_CORRECT:
        /* 需要回转时先缩回，再转动并重新伸出。仅伸缩时可直接修正。 */
        r->align.correcting = previous != r->align.rotate ? 3 : 1;
        return;
    case IMAGE_READY:
        r->align.active = false;
        if (a->type == VERIFY_DROP) {
            if (!Match_Commit(&r->match, &r->transfer)) {
                Race_Fail(r, "inventory");
                return;
            }
            r->verified = true;
        }
        ++r->index;
        break;
    }
}

static void record_posture(Race *r, const Action *a)
{
    const RaceConfig *c = r->cfg;
    if (a->type == READ_AXIS) {
        /* 实车执行层只有在轴已设零、停稳、位于收车点时才返回成功。 */
        r->parked[a->channel] = true;
    } else if (a->type == MOVE_AXIS) {
        int32_t park = a->channel == ARM_ROTATE ? c->folded_rotate :
                       a->channel == ARM_LIFT ? c->safe_lift : c->folded_reach;
        r->parked[a->channel] = a->value == park;
    } else if (a->type == SET_SERVO) {
        r->pulse_us[a->channel] = a->value;
        if (a->channel == CLAW) r->holding = a->value == c->closed_us;
    }
}

bool Race_Reply(Race *r, const RaceReply *reply, uint32_t now)
{
    const Action *a = &r->order.action;
    if (r->state != RACE_RUNNING || !r->pending || reply->ticket != r->order.ticket ||
        !time_left(r, now)) return false;
    r->pending = false;
    if (reply->error) {
        if (r->cfg->tolerant_mode && !r->observing) {
            if (a->type == UPDATE_DISPLAY) {
                Race_NoteWarning(r, "screen_skip");
                ++r->index;
                return true;
            }
            if (is_image(a->type))
                return tolerate_vision(r, a, NULL);
        }
        Race_Fail(r, reply->error);
        return true;
    }
    record_posture(r, a);
    if (a->type == TURN_TO) {
        r->heading_deg = a->value;
    } else if (a->type == DRIVE_LINE) {
        r->position = a->end;
        if (r->route.end[r->leg].x == a->end.x &&
            r->route.end[r->leg].y == a->end.y) ++r->leg;
    } else if (a->type == COMMIT_ONLY) {
        if (!Match_Commit(&r->match, &r->transfer)) {
            Race_Fail(r, "inventory");
            return true;
        }
        r->verified = true;
        ++r->index;
    } else if (r->align.correcting) {
        --r->align.correcting;
        /* 正常纠偏后再次观察，容错退回时 active 已清零。 */
        if (!r->align.correcting && !r->align.active) ++r->index;
    } else if (is_image(a->type)) {
        accept_image(r, &reply->image);
    } else if (a->type == SCAN_CODE) {
        if (reply->code[15] || !Match_AcceptCode(&r->match, reply->code)) {
            /* 保留原始扫码截止时间，非法内容不延长等待。 */
            r->pending = true;
            return false;
        }
        ++r->index;
    } else {
        if (a->type == SCAN_MAP) {
            if (reply->map.count > MAX_POSTS) Race_Fail(r, "map_size");
            else {
                r->map = reply->map;
                if (!Route_AllReachable(r->cfg, &r->map)) Race_Fail(r, "no_route");
            }
        }
        ++r->index;
    }
    return true;
}
