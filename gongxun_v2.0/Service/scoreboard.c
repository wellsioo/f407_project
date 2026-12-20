/* 比赛串口屏。沿用旧车的 4 个任务码文本控件，增加抓取与放置数。
 * 屏内 page0 静态排版，三个加号、两项计数的文字标签由屏内工程绘制。
 * 不从屏幕接收运动命令，不在电机任务中等待串口。 */
#include "scoreboard.h"
#include "serial.h"
#include "task_code.h"
#include <stdio.h>
#include <string.h>

#define TEXT_FIELDS 6U
#define END_MARK "\xFF\xFF\xFF"
static const char *const widget[TEXT_FIELDS] = {"t0", "t2", "t3", "t4", "t1", "t6"};

typedef enum { SELECT_PAGE, CHECK_PAGE, READ_TEXT } Phase;
static struct {
    Port port;
    ScreenState state;
    Phase phase;
    uint32_t started;
    const char *error;
    char value[TEXT_FIELDS][4];   /* 3 位数字及结尾 */
    uint8_t rx[24];
    unsigned used, end_bytes, index;
    bool counts_only, fast_counts;
} display;

ScreenState Screen_State(void) { return display.state; }
const char *Screen_Error(void) { return display.error ? display.error : "-"; }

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
        return update_fields();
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
    if (display.state == SCREEN_WAIT) return false;
    if (picked > 12 || placed > 12 || (code && !TaskCode_Parse(code, &parsed)))
        return fault("screen_value");
    if (c->screen_port != 2 && c->screen_port != 4) return fault("screen_port");
    display.port = c->screen_port == 4 ? PORT_SCREEN : PORT_QR;
    if (!Serial_OpenScreen(display.port, (uint32_t)c->screen_baud)) return fault("screen_port");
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
    if (c->screen_port != 2 && c->screen_port != 4) return false;
    display.port = c->screen_port == 4 ? PORT_SCREEN : PORT_QR;
    return Serial_OpenScreen(display.port, (uint32_t)c->screen_baud);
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
