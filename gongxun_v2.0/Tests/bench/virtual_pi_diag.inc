/* 只模拟 U10 树莓派串口对端。每次轮询都检查电机串口、舵机和比赛任务。 */
static void diag_step(uint32_t dt, const char *line, const char *expected)
{
    tick += dt;
    command(line, expected);
    assert(!(USART3->CR1 & USART_CR1_TXEIE) && MotorBus_Idle());
    assert(!Servo_Busy() && !TIM3->CCER && !TIM4->CCER && !RaceApp_Locked());
}

static void diag_answer(unsigned long ticket, const char *body)
{
    char response[112];
    snprintf(response, sizeof(response), "R %lu %s", ticket, body);
    pi_answer(response);
}

/* 从实际发出的 Q 帧取请求号，独立验证命令和校验和。长测试中持续回心跳，
 * 以区分链路中断与相机一直返回同一帧。expected 为空时只取首次心跳。 */
static unsigned long diag_request(const char *expected)
{
    char *p = (char *)bytes;
    unsigned long ticket = 0;
    drain(PORT_PI);
    while (*p) {
        unsigned long id, nonce;
        char *verb;
        char *star = strchr(p, '*'), *end = strchr(p, '\n');
        assert(star && end && end == star + 5);
        *star = *end = 0;
        assert(strtoul(star + 1, NULL, 16) == PiLink_Crc(p));
        assert(sscanf(p, "Q %lu", &id) == 1);
        verb = strchr(p + 2, ' ');
        assert(verb);
        ++verb;
        if (id == 0) {
            char pong[48];
            assert(sscanf(verb, "PING %lu", &nonce) == 1 && nonce == tick);
            if (!expected) return nonce;
            snprintf(pong, sizeof(pong), "PONG %lu", nonce);
            diag_answer(0, pong);
        } else {
            assert(expected && !strcmp(verb, expected) && !ticket);
            ticket = id;
        }
        p = end + 1;
    }
    return ticket;
}

static void diag_start(unsigned id, const char *args, bool reply)
{
    char line[80], expected[96];
    snprintf(line, sizeof(line), "pidiag %u %s\n", id, args);
    snprintf(expected, sizeof(expected), "PITEST id=%u item=link state=wait baud=115200", id);
    diag_step(1, line, expected);
    diag_step(0, "", "");
    assert(PORT_PI == PORT_UART5 && Serial_Stats(PORT_PI).baud == 115200U);
    assert(((GPIOC->AFR[1] >> 16) & 15U) == 8 && ((GPIOD->AFR[0] >> 8) & 15U) == 8);
    assert(diag_request(NULL) == tick);
    snprintf(line, sizeof(line), "PONG %lu", (unsigned long)(reply ? tick : tick - 1U));
    diag_answer(0, line);
    snprintf(expected, sizeof(expected), "PITEST id=%u item=link state=ok ms=8", id);
    diag_step(8, "", reply ? expected : "");
    if (!reply) assert(!strstr((char *)bytes, "state=ok"));
}

static void check_retried_frame_age(void)
{
    const RaceOrder order = {.action = {.type = AIM, .where = {PROCESS, 1}}, .ticket = 13};
    const char *watch = "WATCH aim process 1 0 1";
    RaceReply reply;
    unsigned long wire_ticket;

    assert(PiLink_Open(115200, tick));
    assert(PiLink_Probe(&order, 1, tick));
    PiLink_Poll(tick);
    wire_ticket = diag_request(watch);
    assert(wire_ticket);

    /* 首次 OBS 丢失，对端收到同一票号后照原样返回缓存。 */
    tick += 200;
    PiLink_Poll(tick);
    assert(diag_request(watch) == wire_ticket);
    diag_answer(wire_ticket, "OBS 301 20 95 0 1 3 -4 1");
    tick += 20;
    PiLink_Poll(tick);
    assert(PiLink_Reply(&reply) && reply.ticket == order.ticket && !reply.error);
    assert(reply.image.frame == 301 && reply.image.age_ms == 240);
    puts("PASS Pi cached observation: retry does not reset frame age");
}

static void check_pi_diag(void)
{
    unsigned long ticket;
    unsigned i;
    uint32_t started;
    char body[96];
    diag_start(123, "all_process 1 1", true);
    assert(strstr((char *)bytes, "item=map state=wait"));
    ticket = diag_request("MAP 1");
    assert(ticket);
    diag_answer(ticket, "MAP 2 0");  /* 错误启停区不能推进流程 */
    diag_step(1, "", "");
    assert(!strstr((char *)bytes, "state=ok") && !drain(PORT_PI));
    diag_answer(ticket, "MAP 1 0");
    diag_step(10, "", "PITEST id=123 item=map state=ok");
    assert(strstr((char *)bytes, "zone=1 count=0") && strstr((char *)bytes, "item=qr state=wait"));
    ticket = diag_request("QR");
    assert(ticket);
    diag_answer(ticket, "QR 156+123+516+231");
    diag_step(10, "", "PITEST id=123 item=qr state=ok");
    assert(strstr((char *)bytes, "code=156+123+516+231") && strstr((char *)bytes, "item=ring state=wait"));
    for (i = 1; i <= 3; ++i) {
        ticket = diag_request("WATCH aim process 1 0 1");
        assert(ticket);
        snprintf(body, sizeof(body), "OBS %u 20 95 0 1 3 -4 1", 100U+i);
        diag_answer(ticket, body);
        diag_step(10, "", "");
        if (i < 3) {
            assert(!strstr((char *)bytes, "item=ring state=ok"));
            diag_step(60, "", "");
        }
    }
    assert(strstr((char *)bytes, "PITEST id=123 item=ring state=ok"));
    assert(strstr((char *)bytes, "place=process slot=1 frame=103 age=30 conf=95 dx=3 dy=-4 hits=3"));
    assert(strstr((char *)bytes, "PITEST id=123 item=run state=done"));

    diag_start(124, "map 2 3", true);
    ticket = diag_request("MAP 2");
    assert(ticket);
    diag_answer(ticket, "ERR radar");
    diag_step(8, "", "PITEST id=124 item=map state=fail reason=pi_radar");
    assert(strstr((char *)bytes, "PITEST id=124 item=run state=done"));

    diag_start(125, "store 2 3", true);
    started = tick;
    for (i = 0; tick - started < 3300U; ) {
        ticket = diag_request("WATCH aim store 3 0 1");
        if (ticket) {
            ++i;
            diag_answer(ticket, "OBS 201 20 95 0 3 3 -4 1");
        }
        diag_step(10, "", "");
        assert(!strstr((char *)bytes, "item=ring state=ok"));
        if (strstr((char *)bytes, "item=run state=done")) break;
    }
    assert(i >= 3 && tick - started >= 3000U);
    assert(strstr((char *)bytes, "PITEST id=125 item=ring state=fail reason=stale"));
    drain(PORT_PI);

    diag_start(126, "link 1 1", false);  /* 旧的 PONG 不得冒充当前连接 */
    diag_step(2000, "", "PITEST id=126 item=link state=fail reason=timeout");
    assert(strstr((char *)bytes, "PITEST id=126 item=run state=fail reason=timeout"));
    drain(PORT_PI);

    diag_start(127, "qr 1 1", true);
    ticket = diag_request("QR");
    assert(ticket);
    diag_step(1, "manual l 20\n", "ERR PITEST reason=busy");
    diag_step(1, "pidiag stop\n", "PITEST id=127 item=run state=fail reason=canceled");
    diag_answer(ticket, "QR 156+123+516+231");
    diag_step(350, "", "");
    assert(!strstr((char *)bytes, "PITEST") && !drain(PORT_PI));
    /* 接口不断线但不返回结果，心跳过期必须中止；不能继续到扫码和色环。 */
    diag_start(128, "all_store 2 2", true);
    assert(diag_request("MAP 2"));
    diag_step(1201, "", "PITEST id=128 item=run state=fail reason=pi_lost");
    assert(!strstr((char *)bytes, "item=qr"));
    drain(PORT_PI);

    /* 一个传感器报错时，如果心跳仍正常，后面的项目能独立成功。 */
    diag_start(129, "all_store 2 2", true);
    ticket = diag_request("MAP 2");
    diag_answer(ticket, "ERR radar");
    diag_step(5, "", "item=map state=fail reason=pi_radar");
    assert(strstr((char *)bytes, "item=qr state=wait"));
    ticket = diag_request("QR");
    diag_answer(ticket, "QR 111+111+111+111");
    diag_step(5, "", "");
    assert(!strstr((char *)bytes, "item=qr state=ok"));
    diag_answer(ticket, "QR 156+123+516+231");
    diag_step(5, "", "item=qr state=ok");
    for (i = 1; i <= 5; ++i) {
        ticket = diag_request("WATCH aim store 2 0 1");
        assert(ticket);
        snprintf(body, sizeof(body), "OBS %u 12 98 0 %u 30 -51 1", i, i == 2 ? 3U : 2U);
        diag_answer(ticket, body);
        diag_step(5, "", "");
        if (i < 5) {
            assert(!strstr((char *)bytes, "item=ring state=ok"));
            diag_step(60, "", "");
        }
    }
    assert(strstr((char *)bytes, "item=ring state=ok place=store slot=2 frame=5"));
    assert(strstr((char *)bytes, "dx=30 dy=-51 hits=3"));
    assert(strstr((char *)bytes, "item=run state=done"));
    puts("PASS Pi diagnostics: link, map, QR, rings, stale frames, timeout, cancel, no motion");
    check_retried_frame_age();
}
