/* 比赛串口屏。兼容六控件页面和 320×240 的 TestPlay 原厂页面。
 * 不从屏幕接收运动命令，不在电机任务中等待串口。 */
#include "scoreboard.h"
#include "serial.h"
#include "task_code.h"
#include <stdio.h>
#include <string.h>

#define TEXT_FIELDS 6U
#define END_MARK "\xFF\xFF\xFF"
static const char *const widget[TEXT_FIELDS] = {"t0", "t2", "t3", "t4", "t1", "t6"};
static const char stock_sample[] = "123+456+156+456";

typedef enum { SELECT_PAGE, CHECK_PAGE, PROBE_LAYOUT, READ_TEXT, READ_STOCK } Phase;
static struct {
    Port port;
    ScreenState state;
    Phase phase;
    uint32_t started;
    const char *error;
    char value[TEXT_FIELDS][4];   /* 3 位数字及结尾 */
    char stock_value[24];         /* 完整任务码与两项计数，一次读回 */
    uint8_t rx[24];
    unsigned used, end_bytes, index;
    uint32_t baud;
    bool counts_only, fast_counts, initialize, stock;
} display;

ScreenState Screen_State(void) { return display.state; }
const char *Screen_Error(void) { return display.error ? display.error : "-"; }
bool Screen_StockLayout(void) { return display.stock; }

void Screen_Cancel(void)
{
    display.state = SCREEN_IDLE;
    display.error = NULL;
}

static bool fault(const char *message)
{
    display.state = SCREEN_FAULT;
    display.error = message;
    return false;
}

static bool write_text(const char *text)
{
    return Serial_Write(display.port, (const uint8_t *)text, (uint16_t)strlen(text)) ||
           fault("screen_tx");
}

/* 1 号为 100 px 数字字库，0 号为 40 px 含抓、放。保留两行大字，用
 * 0 号字库单画第一行末尾的加号，避免 100 px 加号把首行撑到 320 px 之外。 */
static bool stock_draw(const char *code, const char *picked, const char *placed, bool counts_only)
{
    char line[68];
    if (!counts_only) {
        if (!write_text("cls 0" END_MARK)) return false;
        if (code && code[0] != '-') {
            snprintf(line, sizeof(line), "xstr 12,0,274,100,1,65535,0,0,1,1,\"%.7s\"" END_MARK, code);
            if (!write_text(line) ||
                !write_text("xstr 286,0,34,100,0,65535,0,1,1,1,\"+\"" END_MARK)) return false;
            snprintf(line, sizeof(line), "xstr 0,100,320,100,1,65535,0,1,1,1,\"%.7s\"" END_MARK, code+8);
            if (!write_text(line)) return false;
        }
    }
    /* 抓、放以原工程 GB2312 编码发送。整块重绘也能覆盖上一轮的两位数。 */
    snprintf(line, sizeof(line), "xstr 0,200,160,40,0,65535,0,1,1,1,\"\xD7\xA5 %.2s\"" END_MARK, picked);
    if (!write_text(line)) return false;
    snprintf(line, sizeof(line), "xstr 160,200,160,40,0,65535,0,1,1,1,\"\xB7\xC5 %.2s\"" END_MARK, placed);
    return write_text(line);
}

static bool update_stock(void)
{
    char code[16], line[48];
    snprintf(code, sizeof(code), "%.3s+%.3s+%.3s+%.3s",
             display.value[0], display.value[1], display.value[2], display.value[3]);
    snprintf(display.stock_value, sizeof(display.stock_value), "%s|%.2s|%.2s",
             code, display.value[4], display.value[5]);
    snprintf(line, sizeof(line), "t0.txt=\"%s\"" END_MARK, display.stock_value);
    display.phase = READ_STOCK;
    return write_text("bkcmd=3" END_MARK) && write_text("vis t0,0" END_MARK) &&
           write_text(line) &&
           stock_draw(code, display.value[4], display.value[5], display.counts_only) &&
           write_text("get t0.txt" END_MARK);
}

static bool get_field(void)
{
    char query[32];
    snprintf(query, sizeof(query), "get %s.txt" END_MARK, widget[display.index]);
    return write_text(query);
}

/* 只有收到当前页面编号后才更新本页。读回时每次只发一条 get，
 * 避免两个相同的三位数因丢帧而错位。 */
static bool update_fields(void)
{
    unsigned i;
    char line[32];
    for (i = display.counts_only ? 4U : 0U; i < TEXT_FIELDS; ++i) {
        snprintf(line, sizeof(line), "%s.txt=\"%s\"" END_MARK, widget[i], display.value[i]);
        if (!write_text(line)) return false;
    }
    display.phase = READ_TEXT;
    display.index = (display.fast_counts && display.counts_only) ? 4U : 0U;
    return get_field();
}

static bool receive_packet(void)
{
    const uint8_t *rx = display.rx;
    unsigned size = display.used;
    const char *expected;
    if (!size) return true;
    if (size == 1 && rx[0] == 0x01) return true;  /* 赋值 ACK 不能证明内容正确 */
    if (rx[0] == 0x65 || rx[0] == 0x67 || rx[0] == 0x68) return true;
    if (display.phase == CHECK_PAGE) {
        if (size != 2 || rx[0] != 0x66 || rx[1] != 0) return fault("screen_page");
        if (display.initialize) {
            display.phase = PROBE_LAYOUT;
            return write_text("get t0.txt" END_MARK);
        }
        return display.stock ? update_stock() : update_fields();
    }
    if (display.phase == PROBE_LAYOUT) {
        if (rx[0] != 0x70) return fault("screen_protocol");
        display.stock = size == sizeof(stock_sample) &&
                        !memcmp(rx+1, stock_sample, sizeof(stock_sample)-1U);
        return display.stock ? update_stock() : update_fields();
    }
    if (display.phase == READ_STOCK) {
        if (rx[0] != 0x70) return fault("screen_protocol");
        if (size != strlen(display.stock_value)+1U || memcmp(rx+1, display.stock_value, size-1U))
            return fault("screen_text");
        display.state = SCREEN_VERIFIED;
        return true;
    }
    if (display.phase != READ_TEXT || rx[0] != 0x70) return fault("screen_protocol");
    expected = display.value[display.index];
    if (size != strlen(expected)+1U || memcmp(rx+1, expected, size-1U))
        return fault("screen_text");
    if (++display.index < TEXT_FIELDS) return get_field();
    display.state = SCREEN_VERIFIED;
    return true;
}

static bool feed(uint8_t byte)
{
    if (byte == 0xFF) {
        if (++display.end_bytes == 3U) {
            bool ok = receive_packet();
            display.used = display.end_bytes = 0;
            return ok;
        }
    } else {
        if (display.end_bytes || display.used == sizeof(display.rx)) return fault("screen_frame");
        display.rx[display.used++] = byte;
    }
    return true;
}

bool Screen_StartMode(const RaceConfig *c, const char *code, unsigned picked,
                      unsigned placed, bool initialize, bool fast_counts, uint32_t now)
{
    TaskCode parsed;
    unsigned i;
    uint8_t old;
    bool unchanged;
    Port port;
    if (display.state == SCREEN_WAIT) return false;
    if (picked > 12 || placed > 12 || (code && !TaskCode_Parse(code, &parsed)))
        return fault("screen_value");
    if (c->screen_port != 2 && c->screen_port != 4) return fault("screen_port");
    port = c->screen_port == 4 ? PORT_SCREEN : PORT_QR;
    if (port != display.port || (uint32_t)c->screen_baud != display.baud) {
        display.stock = false;
        display.state = SCREEN_IDLE;
    }
    display.port = port;
    display.baud = (uint32_t)c->screen_baud;
    if (!Serial_OpenScreen(display.port, display.baud)) return fault("screen_port");
    (void)Serial_RxFault(display.port);
    while (Serial_Read(display.port, &old)) {}
    unchanged = !initialize && display.state == SCREEN_VERIFIED;
    for (i = 0; i < 4; ++i) {
        const char *part = code ? code + 4U*i : "---";
        if (memcmp(display.value[i], part, 3)) unchanged = false;
        memcpy(display.value[i], part, 3);
        display.value[i][3] = 0;
    }
    snprintf(display.value[4], 4, "%u", picked);
    snprintf(display.value[5], 4, "%u", placed);
    display.counts_only = unchanged;
    display.fast_counts = fast_counts;
    display.initialize = initialize;
    display.used = display.end_bytes = 0;
    display.error = NULL;
    display.started = now;
    display.state = SCREEN_WAIT;
    if (initialize) {
        display.phase = SELECT_PAGE;
        return write_text("page 0" END_MARK);
    }
    display.phase = CHECK_PAGE;
    return write_text("sendme" END_MARK);
}

bool Screen_Start(const RaceConfig *c, const char *code, unsigned picked,
                  unsigned placed, bool initialize, uint32_t now)
{
    return Screen_StartMode(c, code, picked, placed, initialize, false, now);
}

static bool open_screen_port(const RaceConfig *c)
{
    Port port;
    if (c->screen_port != 2 && c->screen_port != 4) return false;
    port = c->screen_port == 4 ? PORT_SCREEN : PORT_QR;
    if (port != display.port || (uint32_t)c->screen_baud != display.baud) display.stock = false;
    display.port = port;
    display.baud = (uint32_t)c->screen_baud;
    return Serial_OpenScreen(display.port, display.baud);
}

static void raw_write_text(const char *name, const char *value)
{
    char line[48];
    int n = snprintf(line, sizeof(line), "%s.txt=\"%s\"" END_MARK, name, value);
    if (n > 0 && n < (int)sizeof(line))
        (void)Serial_Write(display.port, (const uint8_t *)line, (uint16_t)n);
}

void Screen_BlindWrite(const RaceConfig *c, const char *code, unsigned picked, unsigned placed)
{
    unsigned i;
    char val[4];
    if (!open_screen_port(c)) return;
    if (display.stock) {
        TaskCode parsed;
        char count[4];
        if (picked <= 12U && placed <= 12U && (!code || TaskCode_Parse(code, &parsed))) {
            snprintf(val, sizeof(val), "%u", picked);
            snprintf(count, sizeof(count), "%u", placed);
            if (write_text("vis t0,0" END_MARK)) (void)stock_draw(code, val, count, false);
        }
        return;
    }
    for (i = 0; i < 4U; ++i) {
        if (code && code[0]) {
            memcpy(val, code + 4U * i, 3U);
            val[3] = '\0';
        } else {
            strcpy(val, "---");
        }
        raw_write_text(widget[i], val);
    }
    snprintf(val, sizeof(val), "%u", picked);
    raw_write_text("t1", val);
    snprintf(val, sizeof(val), "%u", placed);
    raw_write_text("t6", val);
}

void Screen_ShowFault(const RaceConfig *c, const char *code, unsigned picked,
                      unsigned placed, uint8_t fault_id, const char *stage)
{
    char err_code[8], banner[20], num[8], stg[8];
    bool has_code = code && code[0];
    if (!c->fault_screen || !open_screen_port(c)) return;
    display.state = SCREEN_IDLE;
    if (display.stock) {
        Screen_BlindWrite(c, has_code ? code : NULL, picked, placed);
        return;
    }
    snprintf(err_code, sizeof(err_code), "E%02u", (unsigned)fault_id);
    snprintf(banner, sizeof(banner), "%s %.10s", err_code, stage ? stage : "-");
    if (!has_code || c->fault_screen == 2) {
        raw_write_text("t0", "ERR");
        raw_write_text("t2", err_code);
        snprintf(stg, sizeof(stg), "S%.2s", stage ? stage : "-");
        raw_write_text("t3", stg);
        raw_write_text("t4", "FLT");
        snprintf(num, sizeof(num), "%u", picked);
        raw_write_text("t1", num);
        snprintf(num, sizeof(num), "%u", placed);
        raw_write_text("t6", num);
    } else {
        Screen_BlindWrite(c, code, picked, placed);
    }
    raw_write_text("t9", banner);
}

ScreenState Screen_Poll(uint32_t now)
{
    unsigned budget = 128;
    uint8_t byte;
    if (display.state != SCREEN_WAIT) return display.state;
    if (Serial_RxFault(display.port)) fault("screen_uart");
    else if (now - display.started >= 1200U) fault("screen_timeout");
    else if (display.phase == SELECT_PAGE) {
        /* 切页可能带来初始化消息，给页面留出加载时间并丢弃之前的回包。 */
        if (now - display.started >= 100U && Serial_TxIdle(display.port)) {
            while (Serial_Read(display.port, &byte)) {}
            display.phase = CHECK_PAGE;
            write_text("sendme" END_MARK);
        }
    } else {
        while (budget-- && display.state == SCREEN_WAIT && Serial_Read(display.port, &byte))
            if (!feed(byte)) break;
    }
    return display.state;
}
