#include "route.h"
#include <math.h>

/* 命题图 1。车头始终朝向二维码板所在的右边界，转角处停车换平移方向。 */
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

static bool prepare_grid(const RaceConfig *cfg, const ObstacleMap *map)
{
    float angle = cfg->yaw_limit * (3.14159265f / 180.0f);
    int pad = (int)ceilf(0.5f * cfg->body_mm * (cosf(angle) + sinf(angle))) + cfg->margin_mm;
    int i, x, y;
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
    for (x = 550; x <= 1400; x += 850)
        for (y = 550; y <= 1400; y += 850)
            block(x, y, x+450, y+450, pad);
    block(0, 910, 150, 1490, pad);     /* 暂存 */
    block(910, 0, 1490, 150, pad);     /* 粗加工 */
    block(950, 2315, 1450, 2400, pad); /* 转盘在随机范围内的包络 */
    if (cfg->zone == 1) block(2100, 0, 2400, 300, pad);
    else block(2100, 2100, 2400, 2400, pad);
    for (n = 0; n < map->count; ++n) {
        FieldPoint p = map->post[n];
        if (p.x < 0 || p.x > 2400 || p.y < 0 || p.y > 2400) return false;
        block(p.x-25, p.y-25, p.x+25, p.y+25, pad);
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
