#include "match.h"
#include <string.h>

/* 从这里读整场比赛。每个搬运阶段按任务码顺序连续做三件。
 * 转场前必须已卸到车槽或场地，不能抓在手上跨区。 */
typedef struct { MatchStage stage; uint8_t batch; } Phase;
static const Phase schedule[] = {
    {CHECK_ROBOT, 1}, {SURVEY_FIELD, 1},
    {GO_QR, 1},       {READ_QR, 1},

    {GO_RAW, 1},      {LOAD_RAW, 1},
    {GO_PROCESS, 1},  {UNLOAD_PROCESS, 1}, {LOAD_PROCESS, 1},
    {GO_STORE, 1},    {PLACE_BASE, 1},

    {GO_RAW, 2},      {LOAD_RAW, 2},
    {GO_PROCESS, 2},  {UNLOAD_PROCESS, 2}, {LOAD_PROCESS, 2},
    {GO_STORE, 2},    {PLACE_TOP, 2},

    {RETURN_HOME, 2}, {FINISH, 2}
};

void Match_Start(Match *m) { memset(m, 0, sizeof(*m)); }
MatchStage Match_Stage(const Match *m) { return schedule[m->step].stage; }
uint8_t Match_Batch(const Match *m) { return schedule[m->step].batch; }

const char *Match_StageName(MatchStage stage)
{
    static const char *const names[] = {
        "check", "survey", "go_qr", "qr", "go_raw", "raw", "go_process",
        "put_process", "get_process", "go_store", "base", "stack", "home", "finish"
    };
    return (unsigned)stage <= FINISH ? names[stage] : "unknown";
}

const char *Match_PlaceName(Place place)
{
    static const char *const names[] = {"raw", "tray", "process", "store", "stack"};
    return (unsigned)place <= STACK ? names[place] : "unknown";
}

void Match_Advance(Match *m)
{
    if (Match_Stage(m) != FINISH) {
        ++m->step;
        m->item = 0;
    }
}

void Match_ForceReturnHome(Match *m)
{
    while (Match_Stage(m) < RETURN_HOME) Match_Advance(m);
    m->forced_home = true;
}

bool Match_AcceptCode(Match *m, const char *code)
{
    if (Match_Stage(m) != READ_QR || m->code[0] || !TaskCode_Parse(code, &m->plan))
        return false;
    memcpy(m->code, code, sizeof(m->code));
    Match_Advance(m);
    return true;
}

/* 到下一个工位时，车槽必须恰好装着本批三色或全部为空。
 * 即使调度顺序以后有改动，也不允许漏取、带错料或提前离开加工区。 */
bool Match_CanDrive(const Match *m)
{
    unsigned i;
    MatchStage stage = Match_Stage(m);
    unsigned batch = Match_Batch(m) - 1U;
    bool loaded = stage == GO_PROCESS || stage == GO_STORE;
    if (m->trial || (!loaded && stage != GO_QR && stage != READ_QR &&
                     stage != GO_RAW && stage != RETURN_HOME)) return false;
    if (m->forced_home && stage == RETURN_HOME) return true;
    for (i = 0; i < 3; ++i) {
        uint8_t expected = loaded ? m->plan.color[batch][i] : 0;
        if (m->actual.process[i] || m->actual.tray[i] != expected) return false;
        if (batch && !m->actual.base[i]) return false;
        if (stage == RETURN_HOME && m->actual.top[i] != m->actual.base[i]) return false;
    }
    return true;
}

static uint8_t *contents(Inventory *a, Location where)
{
    unsigned i = where.slot - 1U;
    if (i >= 3) return NULL;
    switch (where.place) {
    case ONBOARD: return &a->tray[i];
    case PROCESS: return &a->process[i];
    case STORAGE: return &a->base[i];
    case STACK:   return &a->top[i];
    default:      return NULL; /* 转盘每批由裁判供料，通过视觉验证 */
    }
}

static bool can_transfer(Inventory *a, const Transfer *t)
{
    uint8_t *src = contents(a, t->source);
    uint8_t *dst = contents(a, t->destination);
    if (!dst || *dst != 0 || (src && *src != t->color)) return false;
    if (t->destination.place == STACK && a->base[t->destination.slot-1] != t->color)
        return false;
    return true;
}

/* 车槽按抓取次序分配。加工按第 2 / 4 段。上层靠同色下层查表。 */
bool Match_Transfer(const Match *m, Transfer *t)
{
    unsigned b = Match_Batch(m) - 1U, i = m->item;
    Inventory snapshot = m->actual;
    Location tray = {ONBOARD, (uint8_t)(i + 1U)};
    Location process = {PROCESS, m->plan.processing[b][i]};
    if (!m->code[0]) return false;
    t->color = m->plan.color[b][i];
    switch (Match_Stage(m)) {
    case LOAD_RAW:
        t->source.place = RAW;
        t->source.slot = 1;
        t->destination = tray;
        break;
    case UNLOAD_PROCESS:
        t->source = tray;
        t->destination = process;
        break;
    case LOAD_PROCESS:
        t->source = process;
        t->destination = tray;
        break;
    case PLACE_BASE:
    case PLACE_TOP:
        t->source = tray;
        t->destination.place = b ? STACK : STORAGE;
        t->destination.slot = m->plan.storage[b][i];
        break;
    default:
        return false;
    }
    return can_transfer(&snapshot, t);
}

static bool same_location(Location a, Location b)
{
    return a.place == b.place && a.slot == b.slot;
}

bool Match_Commit(Match *m, const Transfer *move)
{
    Transfer expected;
    uint8_t *src;
    if (!Match_Transfer(m, &expected) || expected.color != move->color ||
        !same_location(expected.source, move->source) ||
        !same_location(expected.destination, move->destination)) return false;
    src = contents(&m->actual, move->source);
    if (src) *src = 0;
    *contents(&m->actual, move->destination) = move->color;
    if (move->destination.place == ONBOARD) ++m->actual.picked;
    else ++m->actual.placed;
    if (m->trial) {
        m->step = sizeof(schedule)/sizeof(schedule[0]) - 1U;
        m->item = 0;
    } else if (++m->item == 3U) Match_Advance(m);
    return true;
}

/* 从同一张流程表推导单件测试的前置摆放条件，不复制 24 张测试表。 */
bool Match_Trial(Match *m, const char *code, unsigned transfer_number)
{
    Transfer t;
    if (transfer_number < 1 || transfer_number > 24) return false;
    Match_Start(m);
    while (Match_Stage(m) != READ_QR) Match_Advance(m);
    if (!Match_AcceptCode(m, code)) return false;
    while (Match_Stage(m) != FINISH) {
        if (!Match_Transfer(m, &t)) {
            Match_Advance(m);
        } else if (--transfer_number == 0) {
            m->trial = true;
            m->actual.picked = m->actual.placed = 0;
            return true;
        } else if (!Match_Commit(m, &t)) return false;
    }
    return false;
}
