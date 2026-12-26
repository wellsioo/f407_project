/* 虚拟 page0 文本控件，只走真实 UART 中断。测试时内存代替屏幕。 */
#include "scoreboard.h"

static char screen_text[10][24];
static unsigned refresh_count;
static unsigned code_writes;
static bool bad_screen;
static bool stock_screen, reject_stock_draw;
static unsigned stock_command_count, stock_full_draws;
static char stock_rows[2][9], stock_counts[2][5];

static void virtual_screen(Port port)
{
    size_t length = drain(port);
    char *p = (char *)bytes;
    char *end = p + length;
    while (p < end) {
        unsigned id;
        char *terminator = strstr(p, "\xFF\xFF\xFF");
        assert(terminator && terminator + 3 <= end);
        *terminator = 0;
        if (!strcmp(p, "page 0")) {
            memset(screen_text, 0, sizeof(screen_text));
            if (stock_screen) strcpy(screen_text[0], "123+456+156+456");
        } else if (!strcmp(p, "sendme")) {
            static const uint8_t answer[] = {0x66, 0x00, 0xff, 0xff, 0xff};
            peripheral_reply(port, length, answer, sizeof(answer));
        } else if (sscanf(p, "get t%u.txt", &id) == 1) {
            char frame[32];
            assert(id < 7U && id != 5U);
            int n = snprintf(frame, sizeof(frame), "\x70%s\xFF\xFF\xFF",
                             bad_screen ? "999" : screen_text[id]);
            peripheral_reply(port, length, frame, (size_t)n);
            if (id == 6U) ++refresh_count;
        } else if (stock_screen &&
                   (!strcmp(p, "bkcmd=3") || !strcmp(p, "vis t0,0") || !strcmp(p, "cls 0") ||
                    !strncmp(p, "xstr ", 5))) {
            const char *ack = "\x01\xFF\xFF\xFF";
            if (!strcmp(p, "cls 0")) {
                ++stock_full_draws;
                memset(stock_rows, 0, sizeof(stock_rows));
            }
            if (!strncmp(p, "xstr ", 5)) {
                ++stock_command_count;
                if (!strncmp(p, "xstr 12,0,", 10))
                    assert(sscanf(strchr(p, '"'), "\"%7[0-9+]\"", stock_rows[0]) == 1);
                else if (!strncmp(p, "xstr 286,0,", 11))
                    strcat(stock_rows[0], "+");
                else if (!strncmp(p, "xstr 0,100,", 11))
                    assert(sscanf(strchr(p, '"'), "\"%7[0-9+]\"", stock_rows[1]) == 1);
                else {
                    const char *label = strchr(p, '"')+1;
                    unsigned slot = !strncmp(p,"xstr 0,200,",11) ? 0U : 1U;
                    assert(!memcmp(label, slot ? "\xB7\xC5 " : "\xD7\xA5 ", 3));
                    assert(sscanf(label+3, "%2[0-9]", stock_counts[slot]) == 1);
                }
                if (reject_stock_draw) ack = "\x1A\xFF\xFF\xFF";
            }
            peripheral_reply(port, length, ack, 4);
        } else {
            char value[24];
            assert(sscanf(p, "t%u.txt=\"%23[0-9A-Za-z_ :+|-]\"", &id, value) == 2 &&
                   id < 10U && id != 5U && id != 7U && id != 8U);
            strcpy(screen_text[id], value);
            if (id != 1U && id != 6U && id != 9U) ++code_writes;
            if (id != 9U) peripheral_reply(port, length, "\x01\xFF\xFF\xFF", 4);
        }
        p = terminator + 3;
    }
}

static void check_stock_screen(void)
{
    unsigned i, paints;
    RaceConfig cfg;
    RaceConfig_Default(&cfg);
    cfg.screen_baud = 9600;
    stock_screen = true;
    assert(Screen_Start(&cfg, "256+123+526+231", 12, 10, true, tick));
    for (i = 0; i < 300 && Screen_State() == SCREEN_WAIT; ++i) {
        virtual_screen(PORT_SCREEN);
        Screen_Poll(++tick);
    }
    assert(Screen_State() == SCREEN_VERIFIED && Screen_StockLayout());
    assert(!strcmp(stock_rows[0], "256+123+") && !strcmp(stock_rows[1], "526+231"));
    assert(!strcmp(screen_text[0], "256+123+526+231|12|10"));
    assert(!strcmp(stock_counts[0], "12") && !strcmp(stock_counts[1], "10"));
    paints = stock_full_draws;
    assert(Screen_Start(&cfg, "256+123+526+231", 12, 11, false, tick));
    for (i = 0; i < 300 && Screen_State() == SCREEN_WAIT; ++i) {
        virtual_screen(PORT_SCREEN);
        Screen_Poll(++tick);
    }
    assert(Screen_State() == SCREEN_VERIFIED && stock_full_draws == paints);
    assert(!strcmp(stock_counts[1], "11"));
    assert(Screen_Start(&cfg, NULL, 0, 0, true, tick));
    for (i = 0; i < 300 && Screen_State() == SCREEN_WAIT; ++i) {
        virtual_screen(PORT_SCREEN);
        Screen_Poll(++tick);
    }
    assert(Screen_State() == SCREEN_VERIFIED && !stock_rows[0][0] && !stock_rows[1][0]);
    assert(!strcmp(stock_counts[0], "0") && !strcmp(stock_counts[1], "0"));
    reject_stock_draw = true;
    assert(Screen_Start(&cfg, "256+123+526+231", 0, 0, false, tick));
    for (i = 0; i < 300 && Screen_State() == SCREEN_WAIT; ++i) {
        virtual_screen(PORT_SCREEN);
        Screen_Poll(++tick);
    }
    assert(Screen_State() == SCREEN_FAULT && !strcmp(Screen_Error(), "screen_protocol"));
    assert(stock_command_count >= 9);
    reject_stock_draw = stock_screen = false;
    Screen_Cancel();
    puts("PASS TestPlay: four groups, three plus signs, counts only, clear, and failed drawing");
}

/* 逐字节通过真实 IRQ 注入。屏可不回赋值 ACK，只有最后一个 FF 到达才算读完。 */
static void split_packet(const uint8_t *packet, size_t size, ScreenState last)
{
    size_t i;
    for (i = 0; i < size; ++i) {
        inject(PORT_SCREEN, packet + i, 1);
        assert(Screen_Poll(++tick) == (i + 1 == size ? last : SCREEN_WAIT));
    }
}

static void check_screen_stream(const RaceConfig *cfg)
{
    static const char code[] = "623+321+326+132";
    static const char *const field[] = {"t0", "t2", "t3", "t4", "t1", "t6"};
    static const char *const value[] = {"623", "321", "326", "132", "10", "9"};
    static const uint8_t page[] = {0x66, 0, 0xff, 0xff, 0xff};
    static const uint8_t wrong[] = {0x66, 1, 0xff, 0xff, 0xff};
    static const uint8_t broken[] = {0x66, 0, 0xff, 0xff, 0x70};
    static const uint8_t ack[] = {1, 0xff, 0xff, 0xff};
    unsigned i;
    char text[32];

    assert(Screen_Start(cfg, code, 10, 9, false, tick));
    assert(!Screen_Start(cfg, code, 0, 0, true, tick)); /* 同时写屏不允许抢占 */
    assert(drain(PORT_SCREEN) == 9 && !memcmp(bytes, "sendme\xff\xff\xff", 9));
    split_packet(page, sizeof(page), SCREEN_WAIT);
    assert(drain(PORT_SCREEN));
    for (i = 0; i < 6; ++i) {
        snprintf(text, sizeof(text), "%s.txt=\"%s\"\xff\xff\xff", field[i], value[i]);
        assert(strstr((char *)bytes, text));
    }
    for (i = 0; i < 6; ++i) {
        if (i) assert(drain(PORT_SCREEN));
        snprintf(text, sizeof(text), "get %s.txt\xff\xff\xff", field[i]);
        assert(strstr((char *)bytes, text));
        snprintf(text, sizeof(text), "\x70%s\xff\xff\xff", value[i]);
        split_packet((const uint8_t *)text, strlen(text), i == 5 ? SCREEN_VERIFIED : SCREEN_WAIT);
    }
    assert(!drain(PORT_SCREEN));

    assert(Screen_Start(cfg, code, 11, 9, false, tick));
    assert(drain(PORT_SCREEN));
    split_packet(wrong, sizeof(wrong), SCREEN_FAULT);
    assert(!strcmp(Screen_Error(), "screen_page") && !drain(PORT_SCREEN));
    assert(Screen_Start(cfg, code, 11, 9, false, tick));
    assert(drain(PORT_SCREEN));
    split_packet(broken, sizeof(broken), SCREEN_FAULT);
    assert(!strcmp(Screen_Error(), "screen_frame"));
    assert(Screen_Start(cfg, code, 11, 9, false, tick));
    assert(drain(PORT_SCREEN));
    usarts[PORT_SCREEN].SR = USART_SR_ORE | USART_SR_TC;
    irq[PORT_SCREEN]();
    assert(Screen_Poll(++tick) == SCREEN_FAULT && !strcmp(Screen_Error(), "screen_uart"));

    /* 即使跨过 32 位时基回绕，只有 ACK 也必须超时。 */
    assert(Screen_Start(cfg, code, 11, 9, false, UINT32_MAX-199U));
    assert(drain(PORT_SCREEN));
    inject(PORT_SCREEN, page, sizeof(page));
    assert(Screen_Poll(0) == SCREEN_WAIT && drain(PORT_SCREEN));
    inject(PORT_SCREEN, ack, sizeof(ack));
    assert(Screen_Poll(999) == SCREEN_WAIT);
    assert(Screen_Poll(1000) == SCREEN_FAULT && !strcmp(Screen_Error(), "screen_timeout"));
}

static void check_screen(void)
{
    unsigned i;
    RaceConfig cfg;
    RaceConfig_Default(&cfg);
    command("screen test 155+123+516+231 2 3\n", "ERR SCREEN");
    command("screen test 156+123+516+231 13 3\n", "ERR SCREEN");
    command("screen test 156+123+516+231 7 4\n", "SCREEN state=writing");
    command("cfg begin\n", "ERR PARAM");
    assert(PORT_SCREEN == PORT_AUX && PORT_PI != PORT_SCREEN);
    assert(((GPIOC->AFR[1] >> 8) & 255U) == 0x88U); /* PC10/11 AF8 */
    assert(!Serial_OpenScreen(PORT_PI, 115200));
    assert(Serial_CanWrite(PORT_SCREEN) && !Serial_CanWrite(PORT_QR));
    assert(Serial_Stats(PORT_SCREEN).baud == (uint32_t)cfg.screen_baud);
    for (i = 0; i < 130 && Screen_State() == SCREEN_WAIT; ++i) {
        virtual_screen(PORT_SCREEN);
        ++tick;
        Bench_Poll();
        drain(PORT_DEBUG);
    }
    assert(Screen_State() == SCREEN_VERIFIED);
    assert(!strcmp(screen_text[0],"156") && !strcmp(screen_text[2],"123"));
    assert(!strcmp(screen_text[3],"516") && !strcmp(screen_text[4],"231"));
    assert(!strcmp(screen_text[1],"7") && !strcmp(screen_text[6],"4"));

    /* 不读到正确内容不能完成。只发出 TX 也不算成功。 */
    bad_screen = true;
    assert(Screen_Start(&cfg, "156+123+516+231", 8, 4, false, tick));
    virtual_screen(PORT_SCREEN);
    assert(Screen_Poll(++tick) == SCREEN_WAIT);
    virtual_screen(PORT_SCREEN);
    assert(Screen_Poll(++tick) == SCREEN_FAULT && !strcmp(Screen_Error(), "screen_text"));
    bad_screen = false;
    assert(Screen_Start(&cfg, NULL, 0, 0, true, tick));
    virtual_screen(PORT_SCREEN);
    tick += 1200;
    assert(Screen_Poll(tick) == SCREEN_FAULT && !strcmp(Screen_Error(),"screen_timeout"));

    check_screen_stream(&cfg);
    cfg.screen_port = 2;
    cfg.screen_baud = 9600;
    assert(Screen_Start(&cfg, NULL, 0, 0, true, tick));
    for (i = 0; i < 130 && Screen_State() == SCREEN_WAIT; ++i) {
        virtual_screen(PORT_QR);
        Screen_Poll(++tick);
    }
    assert(Screen_State() == SCREEN_VERIFIED && Serial_CanWrite(PORT_QR));
    Screen_Cancel();
    command("qr 9600\n","QR U12");
    assert(!Serial_CanWrite(PORT_QR));
    check_stock_screen();
    puts("PASS scoreboard: UART4/USART2, split frames, wrong page/text, UART error, ACK-only timeout, RX-only restore");
}
