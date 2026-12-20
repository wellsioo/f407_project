#include "pi_diag.h"
#include "console.h"
#include "pi_link.h"
#include "vision_gate.h"
#include <string.h>

typedef enum { LINK, MAP, QR, RING, FINISHED } Check;
static const char *const names[] = {"link", "map", "qr", "ring"};
static struct {
    const RaceConfig *cfg;             /* 自检期间禁止编辑参数 */
    uint32_t id, started, retry_at;
    Check item, first;
    bool all, waiting;
    int32_t zone;
    RaceOrder order;
    Alignment alignment;
    const char *last_bad_frame;
} test;

/* 自检序号与比赛的小序号分开，取消后不复用上一轮的应答。 */
static uint32_t sequence;

void PiDiag_Reset(void)
{
    memset(&test, 0, sizeof(test));
}

bool PiDiag_Busy(void)
{
    return test.id != 0;
}

static void result(uint32_t id, const char *item, const char *reason)
{
    Console_Print("PITEST id=%lu item=%s state=fail reason=%s\r\n",
                  (unsigned long)id, item, reason);
}

static void finish(const char *error)
{
    PiLink_Cancel();
    if (error) result(test.id, "run", error);
    else Console_Print("PITEST id=%lu item=run state=done\r\n", (unsigned long)test.id);
    PiDiag_Reset();
}

void PiDiag_Cancel(void)
{
    if (PiDiag_Busy()) finish("canceled");
}

static bool select_mode(const char *mode)
{
    test.order.action.where.place = PROCESS;
    if (!strcmp(mode, "link")) test.first = FINISHED;
    else if (!strcmp(mode, "map")) test.first = MAP;
    else if (!strcmp(mode, "qr")) test.first = QR;
    else {
        if (!strncmp(mode, "all_", 4)) {
            test.all = true;
            mode += 4;
        }
        if (!strcmp(mode, "store")) test.order.action.where.place = STORAGE;
        else if (strcmp(mode, "process")) return false;
        test.first = test.all ? MAP : RING;
    }
    return true;
}

void PiDiag_Command(unsigned n, char **v, const RaceConfig *cfg, bool idle, uint32_t now)
{
    uint32_t id, zone, slot;
    if (n == 2 && !strcmp(v[1], "stop")) {
        PiDiag_Cancel();
        return;
    }
    if (n != 5 || !Console_Number(v[1], 999999, &id) || !id ||
        !Console_Number(v[3], 2, &zone) || !zone || !Console_Number(v[4], 3, &slot) || !slot) {
        Console_Print("ERR PITEST reason=args\r\n");
        return;
    }
    if (!idle || PiDiag_Busy()) {
        result(id, "run", "busy");
        return;
    }
    PiDiag_Reset();
    if (!select_mode(v[2])) {
        result(id, "run", "args");
        return;
    }
    if (!PiLink_Open((uint32_t)cfg->pi_baud, now)) {
        result(id, "run", "ports");
        return;
    }
    test.cfg = cfg;
    test.id = id;
    test.zone = (int32_t)zone;
    test.order.action.where.slot = (uint8_t)slot;
    test.item = LINK;
    test.started = now;
    Console_Print("PITEST id=%lu item=link state=wait baud=%ld\r\n",
                  (unsigned long)id, (long)cfg->pi_baud);
}

static void send_probe(uint32_t now)
{
    test.order.ticket = 0x80000000U | (++sequence & 0x7FFFFFFFU);
    test.waiting = PiLink_Probe(&test.order, test.zone, now);
    if (!test.waiting) finish("dispatch");
}

/* 只要心跳还在，某个传感器单独失败后仍继续下一项。 */
static void advance(uint32_t now)
{
    Check next = test.item == LINK ? test.first :
                 !test.all || test.item == RING ? FINISHED :
                 test.item == MAP ? QR : RING;
    PiLink_Cancel();
    if (next == FINISHED) {
        finish(NULL);
        return;
    }
    test.item = next;
    test.started = now;
    test.order.action.type = next == MAP ? SCAN_MAP : next == QR ? SCAN_CODE : AIM;
    Console_Print("PITEST id=%lu item=%s state=wait\r\n", (unsigned long)test.id, names[next]);
    send_probe(now);
}

/* 色环是否识别成功与夹爪是否对准分开判断。只报告偏移，绝不下发纠偏运动。 */
static bool read_ring(const Observation *image, uint32_t now)
{
    Action *target = &test.order.action;
    Alignment *a = &test.alignment;
    FrameCheck check = VisionGate_Check(a, test.cfg, target, image);
    if (check == FRAME_OFFSET) check = FRAME_OK;
    (void)VisionGate_Update(a, test.cfg, target, image, check, true);
    if (a->consecutive >= test.cfg->stable_frames) {
        Console_Print("PITEST id=%lu item=ring state=ok place=%s slot=%u frame=%lu age=%lu "
                      "conf=%u dx=%d dy=%d hits=%u\r\n",
                      (unsigned long)test.id, Match_PlaceName(target->where.place),
                      (unsigned)image->slot, (unsigned long)image->frame, (unsigned long)image->age_ms,
                      (unsigned)image->confidence, (int)image->dx, (int)image->dy, (unsigned)a->consecutive);
        return true;
    }
    if (check == FRAME_STALE || check == FRAME_OLD) test.last_bad_frame = "stale";
    else if (!image->slot) test.last_bad_frame = "no_target";
    else if (check == FRAME_CONFIDENCE) test.last_bad_frame = "low_conf";
    else if (check == FRAME_SLOT) test.last_bad_frame = "wrong_slot";
    else if (check == FRAME_COLOR) test.last_bad_frame = "occupied";
    else test.last_bad_frame = "unstable";
    test.waiting = false;
    test.retry_at = now;
    return false;
}

void PiDiag_Poll(uint32_t now)
{
    RaceReply reply;
    unsigned long id = test.id;
    uint32_t elapsed = now - test.started;
    if (!id) return;
    PiLink_Poll(now);
    if (test.item == LINK) {
        if (elapsed >= 2000U) {
            result(test.id, "link", "timeout");
            finish("timeout");
        } else if (PiLink_Alive(now)) {
            Console_Print("PITEST id=%lu item=link state=ok ms=%lu\r\n", id, (unsigned long)elapsed);
            advance(now);
        }
        return;
    }
    if (!PiLink_Alive(now)) {
        result(test.id, names[test.item], "pi_lost");
        finish("pi_lost");
        return;
    }
    if (elapsed >= (uint32_t)(test.item == MAP ? test.cfg->scan_ms : test.cfg->vision_ms)) {
        result(test.id, names[test.item], test.last_bad_frame ? test.last_bad_frame : "timeout");
    } else if (!test.waiting) {
        if (now - test.retry_at >= 60U) send_probe(now);
        return;
    } else if (!PiLink_Reply(&reply)) {
        return;
    } else if (reply.error) {
        result(test.id, names[test.item], reply.error);
    } else if (test.item == MAP) {
        Console_Print("PITEST id=%lu item=map state=ok zone=%ld count=%u\r\n",
                      id, (long)test.zone, (unsigned)reply.map.count);
    } else if (test.item == QR) {
        Console_Print("PITEST id=%lu item=qr state=ok code=%s\r\n", id, reply.code);
    } else if (!read_ring(&reply.image, now)) {
        return;
    }
    advance(now);
}
