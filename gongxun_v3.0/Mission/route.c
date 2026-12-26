#include "route.h"
#include <math.h>
#include <stdlib.h>

/* 命题图 1。路径始终使用场地坐标，车头朝向由执行层单独处理。 */
#define STEP 25
#define SIDE (2400 / STEP + 1)
#define CELLS (SIDE * SIDE)
#define BLOCKED 65535U
#define UNKNOWN 65534U
static uint16_t distance_to_goal[CELLS];
static uint16_t queue[CELLS];
static const int directions[4] = {1, -1, SIDE, -SIDE};

/* 同一距离的路线优先减少停车换向。按进入本格时的运动轴分别记账，
 * 只允许往距离减小的邻格走，因此不会出现掉头或循环。 */
enum { ALONG_X, ALONG_Y, START };
static uint8_t turns[CELLS][2];

FieldPoint Route_Home(const RaceConfig *c)
{
    FieldPoint p = {2250, 0};
    p.y = c->zone == 1 ? 2250 : 150;
    return p;
}

static int cell(FieldPoint p)
{
    if (p.x < 0 || p.x > 2400 || p.y < 0 || p.y > 2400 ||
        p.x % STEP || p.y % STEP) return -1;
    return (int)(p.y / STEP * SIDE + p.x / STEP);
}

static FieldPoint point(int i)
{
    FieldPoint p;
    p.x = (i % SIDE) * STEP;
    p.y = (i / SIDE) * STEP;
    return p;
}

/* 障碍按车体半宽和误差余量向外扩。相邻两点之间不可能藏下一个
 * 比 25 mm 还窄的膨胀矩形，因此逐格检查也覆盖直线段。 */
static void block(int left, int bottom, int right, int top, int pad)
{
    int x, y;
    int x0 = left - pad > 0 ? (left - pad + STEP - 1) / STEP : 0;
    int y0 = bottom - pad > 0 ? (bottom - pad + STEP - 1) / STEP : 0;
    int x1 = (right + pad) / STEP;
    int y1 = (top + pad) / STEP;
    for (y = y0; y <= y1 && y < SIDE; ++y)
        for (x = x0; x <= x1 && x < SIDE; ++x)
            distance_to_goal[y*SIDE+x] = BLOCKED;
}

/* 平移用方形膨胀，转身则计算车中心到各矩形最近点的距离。 */
typedef struct { int left, bottom, right, top; } Rect;
static const Rect fixtures[] = {
    {550,550,1000,1000}, {1400,550,1850,1000},
    {550,1400,1000,1850}, {1400,1400,1850,1850},
    {0,910,150,1490}, {910,0,1490,150}, {950,2315,1450,2400}
};
static const Rect other_home[] = {{2100,0,2400,300}, {2100,2100,2400,2400}};
#define FIXTURES (sizeof(fixtures)/sizeof(fixtures[0]))

static const Rect *obstacle(const RaceConfig *c, unsigned i)
{
    return i < FIXTURES ? &fixtures[i] : &other_home[c->zone == 1 ? 0 : 1];
}

static int clearance_squared(const RaceConfig *c, const ObstacleMap *map, FieldPoint p)
{
    int nearest = p.x < p.y ? p.x : p.y;
    unsigned i;
    if (2400-p.x < nearest) nearest = 2400-p.x;
    if (2400-p.y < nearest) nearest = 2400-p.y;
    if (nearest <= 0) return 0;
    nearest *= nearest;
    for (i=0; i<=FIXTURES; ++i) {
        const Rect *b = obstacle(c,i);
        int dx = p.x < b->left ? b->left-p.x : p.x > b->right ? p.x-b->right : 0;
        int dy = p.y < b->bottom ? b->bottom-p.y : p.y > b->top ? p.y-b->top : 0;
        int d = dx*dx + dy*dy;
        if (d < nearest) nearest = d;
    }
    if (map) {
        if (map->count > MAX_POSTS) return 0;
        for (i=0; i<map->count; ++i) {
            FieldPoint post = map->post[i];
            if (post.x<0 || post.x>2400 || post.y<0 || post.y>2400) return 0;
            /* 和直线规划一致，用包围柱子的 50 mm 方形保守计算净空。 */
            int dx = abs(post.x-p.x)-25, dy = abs(post.y-p.y)-25;
            int d = (dx>0 ? dx*dx : 0) + (dy>0 ? dy*dy : 0);
            if (d<nearest) nearest=d;
        }
    }
    return nearest;
}

static int turn_radius(const RaceConfig *c)
{
    return (int)ceilf(c->body_mm * 0.7071068f) + c->margin_mm;
}

bool Route_TurnClear(const RaceConfig *c, FieldPoint p)
{
    return Route_MapTurnClear(c,NULL,p);
}

bool Route_MapTurnClear(const RaceConfig *c, const ObstacleMap *map, FieldPoint p)
{
    int radius = turn_radius(c);
    return clearance_squared(c,map,p) > radius*radius;
}

bool Route_PlaceTurn(const RaceConfig *c, FieldPoint from, Route *route, unsigned *before)
{
    return Route_MapPlaceTurn(c,NULL,from,route,before);
}

bool Route_MapPlaceTurn(const RaceConfig *c, const ObstacleMap *map, FieldPoint from,
                        Route *route, unsigned *before)
{
    /* X、Y 可能各差 arrival_mm。沿空场路线选净空最大处，等距优先复用拐点。
     * 不在起终点转身，新增的两段都至少留 100 mm 给定距控制。 */
    int radius = turn_radius(c) + (int)ceilf(1.414214f*c->arrival_mm);
    int best = 0;
    FieldPoint pivot = from;
    unsigned leg = 0, i;
    bool split = false;
    for (i=0; i<route->count; ++i) {
        FieldPoint end = route->end[i];
        int dx = end.x-from.x, dy = end.y-from.y;
        int length = abs(dx)+abs(dy), mm;
        if (!length || (dx && dy)) return false;
        for (mm=0; mm<length; mm+=STEP) {
            FieldPoint p = {from.x + mm*(dx/length), from.y + mm*(dy/length)};
            int space = clearance_squared(c,map,p);
            if (mm == 0 && i == 0) continue;
            if (mm && (route->count == MAX_WAYPOINTS || mm < 100 || length-mm < 100)) continue;
            if (space > radius*radius && (space > best || (space == best && split && !mm))) {
                best = space;
                pivot = p;
                leg = i;
                split = mm != 0;
            }
        }
        from = end;
    }
    if (!best) return false;
    if (split) {
        for (i=route->count; i>leg; --i) route->end[i] = route->end[i-1];
        route->end[leg++] = pivot;
        ++route->count;
    }
    *before = leg;
    return true;
}

static bool prepare_grid(const RaceConfig *cfg, const ObstacleMap *map)
{
    float angle = cfg->yaw_limit * (3.14159265f / 180.0f);
    int pad = (int)ceilf(0.5f * cfg->body_mm * (cosf(angle) + sinf(angle))) + cfg->margin_mm;
    int i;
    unsigned n;
    if (map->count > MAX_POSTS) return false;
    for (i = 0; i < CELLS; ++i) {
        FieldPoint p = point(i);
        /* 300 mm 启停区内按实际车宽进出。离开后恢复正常侧向余量。 */
        bool home = p.x >= 2100 && (cfg->zone == 1 ? p.y >= 2100 : p.y <= 300);
        int edge = home ? (cfg->body_mm + 1) / 2 : pad;
        distance_to_goal[i] = p.x < edge || p.x > 2400-edge ||
            p.y < edge || p.y > 2400-edge ? BLOCKED : UNKNOWN;
    }
    for (n=0; n<=FIXTURES; ++n) {
        const Rect *b = obstacle(cfg,n);
        block(b->left,b->bottom,b->right,b->top,pad);
    }
    for (n = 0; n < map->count; ++n) {
        FieldPoint p = map->post[n];
        if (p.x < 0 || p.x > 2400 || p.y < 0 || p.y > 2400) return false;
        block(p.x-25, p.y-25, p.x+25, p.y+25, pad+cfg->arrival_mm);
    }
    return true;
}

static unsigned cost(int at, unsigned direction, unsigned incoming)
{
    unsigned axis = direction / 2U;
    int next = at + directions[direction];
    if (distance_to_goal[next] >= distance_to_goal[at]) return 255U;
    return turns[next][axis] + (incoming != START && incoming != axis ? 1U : 0U);
}

static void count_turns(int at)
{
    unsigned incoming, d;
    for (incoming = ALONG_X; incoming <= ALONG_Y; ++incoming) {
        unsigned best = 255U;
        for (d = 0; d < 4; ++d) {
            unsigned n = cost(at, d, incoming);
            if (n < best) best = n;
        }
        turns[at][incoming] = (uint8_t)best;
    }
}

/* 由终点反向扩展。出队时，更靠近终点的邻格已经有换向次数。
 * 外圈必为禁区，不会从一行末端跨到下一行。 */
static bool flood(int start, int end)
{
    int head = 0, tail = 0;
    distance_to_goal[end] = 0;
    turns[end][ALONG_X] = turns[end][ALONG_Y] = 0;
    queue[tail++] = (uint16_t)end;
    while (head < tail) {
        int at = queue[head++];
        unsigned d;
        if (at == start) return true;
        if (start >= 0 && at != end) count_turns(at);
        for (d = 0; d < 4; ++d) {
            int next = at + directions[d];
            if (distance_to_goal[next] == UNKNOWN) {
                distance_to_goal[next] = (uint16_t)(distance_to_goal[at] + 1U);
                queue[tail++] = (uint16_t)next;
            }
        }
    }
    return false;
}

/* 四向平移的边可逆。从起点做一次完整搜索，全部停靠点都能到，
 * 才允许离开启停区。后续每段仍单独生成最短路。 */
bool Route_AllReachable(const RaceConfig *cfg, const ObstacleMap *map)
{
    unsigned i;
    int home = cell(Route_Home(cfg));
    if (home < 0 || !prepare_grid(cfg, map) || distance_to_goal[home] == BLOCKED)
        return false;
    (void)flood(-1, home);
    for (i = 0; i < DOCK_COUNT; ++i) {
        int at = cell(cfg->dock[i]);
        if (at < 0 || distance_to_goal[at] >= UNKNOWN) return false;
    }
    return true;
}

bool Route_Plan(const RaceConfig *cfg, const ObstacleMap *map,
                FieldPoint from, FieldPoint to, Route *route)
{
    int at = cell(from), end = cell(to);
    unsigned incoming = START;
    route->count = 0;
    if (at < 0 || end < 0 || !prepare_grid(cfg, map) ||
        distance_to_goal[at] == BLOCKED || distance_to_goal[end] == BLOCKED ||
        !flood(at, end)) return false;
    while (at != end) {
        unsigned d, chosen = 0, best = 255U;
        for (d = 0; d < 4; ++d) {
            unsigned n = cost(at, d, incoming);
            if (n < best) {
                best = n;
                chosen = d;
            }
        }
        if (best == 255U) return false;
        if (chosen / 2U != incoming) {
            if (route->count >= MAX_WAYPOINTS) return false;
            ++route->count;
            incoming = chosen / 2U;
        }
        at += directions[chosen];
        route->end[route->count - 1] = point(at);
    }
    return true;
}
