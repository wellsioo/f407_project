#include "pi_link.h"
#include "serial.h"
#include "task_code.h"
#include <stdio.h>
#include <string.h>

#define PING_MS 300U
#define LOST_MS 1200U
#define RETRY_MS 200U
static struct {
    char line[PI_LINE_SIZE], request[112];
    unsigned used;
    bool discard, received, ping_ok, pc;
    uint32_t ping_at, pong_at, request_at, sent_at, ticket, wire_ticket;
    int32_t zone;
    ActionType expected;
    RaceReply reply;
} link;
/* 线上传给树莓派的非 PING 票号全进程单调递增，避免跨模式/故障切换时被对端拒收。 */
static uint32_t next_wire_ticket;

static uint32_t alloc_wire_ticket(void)
{
    if (++next_wire_ticket == 0U) ++next_wire_ticket;
    return next_wire_ticket;
}

/* CRC-16/CCITT-FALSE，覆盖星号之前的 ASCII 正文。 */
uint16_t PiLink_Crc(const char *text)
{
    uint16_t crc = 0xFFFFU;
    while (*text) {
        unsigned bit;
        crc ^= (uint16_t)((uint16_t)(uint8_t)*text++ << 8);
        for (bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    return crc;
}

static bool send_line(const char *body)
{
    char line[128];
    int n = snprintf(line, sizeof(line), "%s*%04X\n", body, (unsigned)PiLink_Crc(body));
    return n > 0 && n < (int)sizeof(line) &&
           Serial_Write(link.pc ? PORT_DEBUG : PORT_PI, (const uint8_t *)line, (uint16_t)n);
}

void PiLink_OpenPc(void)
{
    memset(&link, 0, sizeof(link));
    link.pc = true;
}

bool PiLink_Open(uint32_t baud, uint32_t now)
{
    uint8_t old;
    if (!Serial_Open(PORT_PI, baud)) return false;
    memset(&link, 0, sizeof(link));
    (void)Serial_RxFault(PORT_PI);
    while (Serial_Read(PORT_PI, &old)) {}
    link.ping_at = now - PING_MS;
    return true;
}

bool PiLink_Alive(uint32_t now)
{
    return link.ping_ok && now - link.pong_at < LOST_MS;
}

void PiLink_Cancel(void)
{
    link.ticket = 0;
    link.wire_ticket = 0;
    link.received = false;
}

/* 自检和整场共用同一套编码、校验和重发逻辑。只在正式比赛中提供显示数据。 */
static bool request(const RaceOrder *order, int32_t zone, unsigned batch,
                    const Race *race, uint32_t now)
{
    const Action *a = &order->action;
    char *dst = link.request;
    size_t size = sizeof(link.request);
    uint32_t wire = alloc_wire_ticket();
    unsigned long id = (unsigned long)wire;
    int n;
    PiLink_Cancel();
    link.zone = zone;
    switch (a->type) {
    case SCAN_MAP:
        n = snprintf(dst, size, "Q %lu MAP %ld", id, (long)link.zone);
        break;
    case SCAN_CODE:
        n = snprintf(dst, size, "Q %lu QR", id);
        break;
    case UPDATE_DISPLAY: {
        const Match *m;
        if (!race) return false;
        m = &race->match;
        n = snprintf(dst, size, "Q %lu SHOW %s %u %u %s", id, m->code,
                     (unsigned)m->actual.picked, (unsigned)m->actual.placed,
                     m->trial ? "trial" : race->final_display ? "finish" : "run");
        break;
    }
    case AIM:
    case CHECK_SLOT:
    case VERIFY_DROP:
        n = snprintf(dst, size, "Q %lu WATCH %s %s %u %u %u", id, Recipe_Name(a->type),
                     Match_PlaceName(a->where.place), (unsigned)a->where.slot,
                     (unsigned)a->color, batch);
        break;
    default: return false;
    }
    if (n < 1 || n >= (int)size || !send_line(dst)) return false;
    link.expected = a->type;
    link.ticket = order->ticket;
    link.wire_ticket = wire;
    link.request_at = link.sent_at = now;
    return true;
}

bool PiLink_Request(const Race *r, uint32_t now)
{
    return request(&r->order, r->cfg->zone, r->batch, r, now);
}

bool PiLink_Probe(const RaceOrder *order, int32_t zone, uint32_t now)
{
    return request(order, zone, 1U, NULL, now);
}

void PiLink_SendFault(const Race *r, uint8_t fault_id)
{
    char body[112];
    const char *code = (r && r->match.code[0]) ? r->match.code : "---+---+---+---";
    unsigned picked = r ? (unsigned)r->match.actual.picked : 0U;
    unsigned placed = r ? (unsigned)r->match.actual.placed : 0U;
    if (link.pc || !r || !r->cfg->fault_screen) return;
    snprintf(body, sizeof(body), "Q %lu SHOW %s %u %u fault:E%02u",
             (unsigned long)alloc_wire_ticket(), code, picked, placed, (unsigned)fault_id);
    (void)send_line(body);
}

/* 与 debug 的命令解析并发，不能共享 strtok 的隐藏游标。 */
static char *word(char **cursor)
{
    char *start = *cursor;
    char *end = strchr(start, ' ');
    if (end) {
        *end = 0;
        *cursor = end + 1;
    } else *cursor = start + strlen(start);
    return start;
}

static bool number(char **cursor, uint32_t limit, uint32_t *value)
{
    const char *s = word(cursor);
    uint32_t n = 0;
    if (!*s) return false;
    while (*s) {
        unsigned digit = (unsigned)(*s++ - '0');
        if (digit > 9U || digit > limit || n > (limit - digit)/10U) return false;
        n = n*10U + digit;
    }
    *value = n;
    return true;
}

static bool pixel(char **cursor, int16_t *value)
{
    bool negative = **cursor == '-';
    uint32_t n;
    if (negative) ++*cursor;
    if (!number(cursor, 8192, &n)) return false;
    *value = negative ? -(int16_t)n : (int16_t)n;
    return true;
}

static bool parse_map(char *p, ObstacleMap *out)
{
    uint32_t zone, count, i;
    if (!number(&p, 2, &zone) || zone != (uint32_t)link.zone ||
        !number(&p, MAX_POSTS, &count)) return false;
    out->count = (uint8_t)count;
    for (i = 0; i < count; ++i) {
        uint32_t x, y;
        if (!number(&p, 2400, &x) || !number(&p, 2400, &y)) return false;
        out->post[i].x = (int32_t)x;
        out->post[i].y = (int32_t)y;
    }
    return !*p;
}

static bool parse_image(char *p, uint32_t now, Observation *img)
{
    uint32_t confidence, color, slot, stable;
    if (!number(&p, UINT32_MAX, &img->frame) || !number(&p, 60000, &img->age_ms) ||
        !number(&p, 100, &confidence) || !number(&p, 6, &color) ||
        !number(&p, 3, &slot) || !pixel(&p, &img->dx) || !pixel(&p, &img->dy) ||
        !number(&p, 1, &stable) || *p) return false;
    /* 同一 ticket 重发时树莓派可能返回缓存帧。只用首次请求时间，不能刷新帧龄。 */
    img->age_ms += now - link.request_at;
    img->slot = (uint8_t)slot;
    img->color = (uint8_t)color;
    img->confidence = (uint8_t)confidence;
    img->stable = stable != 0;
    return true;
}

static void parse_line(uint32_t now)
{
    char *p = link.line;
    char *star = strchr(p, '*');
    char *type;
    char checksum[5];
    uint32_t id;
    RaceReply *r = &link.reply;
    if (!star || star == p || star[-1] == ' ' || strlen(star+1) != 4) return;
    *star = 0;
    snprintf(checksum, sizeof(checksum), "%04X", (unsigned)PiLink_Crc(p));
    if (strcmp(checksum, star+1) || strcmp(word(&p), "R") || !number(&p, UINT32_MAX, &id))
        return;
    type = word(&p);
    if (!id) {
        uint32_t token;
        if (!strcmp(type, "PONG") && number(&p, UINT32_MAX, &token) &&
            token == link.ping_at && !*p && now - token < PING_MS) {
            link.pong_at = now;
            link.ping_ok = true;
        }
        return;
    }
    if (!link.ticket || id != link.wire_ticket || link.received) return;
    memset(r, 0, sizeof(*r));
    r->ticket = link.ticket;
    if (!strcmp(type, "ERR")) {
        /* 仅接受已知故障码，不把外部文本拼入终端或用作指令。 */
        if (!strcmp(p, "radar")) r->error = "pi_radar";
        else if (!strcmp(p, "camera")) r->error = "pi_camera";
        else if (!strcmp(p, "display")) r->error = "pi_display";
        else if (!strcmp(p, "calibration")) r->error = "pi_calibration";
        else r->error = "pi_error";
    } else if (link.expected == SCAN_MAP && !strcmp(type, "MAP")) {
        if (!parse_map(p, &r->map)) return;
    } else if (link.expected == SCAN_CODE && !strcmp(type, "QR")) {
        TaskCode task;
        if (!TaskCode_Parse(p, &task)) return;
        memcpy(r->code, p, sizeof(r->code));
    } else if (link.expected == UPDATE_DISPLAY && !strcmp(type, "SHOWN") && !*p) {
        /* 显示端完成刷新后才应答。 */
    } else if ((link.expected == AIM || link.expected == CHECK_SLOT ||
                link.expected == VERIFY_DROP) && !strcmp(type, "OBS")) {
        if (!parse_image(p, now, &r->image)) return;
    } else return;
    link.received = true;
}

void PiLink_PcLine(const char *line, uint32_t now)
{
    if (!link.pc || !link.ticket || link.received || strlen(line)>=sizeof(link.line)) return;
    strcpy(link.line,line);
    parse_line(now);
}

void PiLink_Poll(uint32_t now)
{
    uint8_t b;
    unsigned budget = 400;
    if (link.pc) {
        if (link.ticket && !link.received && now - link.sent_at >= RETRY_MS)
            if (send_line(link.request)) link.sent_at = now;
        return;
    }
    if (Serial_RxFault(PORT_PI) && link.used) link.discard = true;
    while (budget-- && Serial_Read(PORT_PI, &b)) {
        if (b == '\r' || b == '\n') {
            link.line[link.used] = 0;
            if (link.used && !link.discard) parse_line(now);
            link.used = 0;
            link.discard = false;
        } else if (b < 32U || b > 126U || link.used + 1 >= sizeof(link.line)) {
            link.discard = true;
        } else if (!link.discard) link.line[link.used++] = (char)b;
    }
    if (now - link.ping_at >= PING_MS) {
        char ping[36];
        snprintf(ping, sizeof(ping), "Q 0 PING %lu", (unsigned long)now);
        if (send_line(ping)) link.ping_at = now;
    }
    if (link.ticket && !link.received && now - link.sent_at >= RETRY_MS)
        if (send_line(link.request)) link.sent_at = now;
}

bool PiLink_Reply(RaceReply *out)
{
    if (!link.received) return false;
    *out = link.reply;
    PiLink_Cancel();
    return true;
}
