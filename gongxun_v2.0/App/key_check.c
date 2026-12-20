#include "key_check.h"
#include "board.h"
#include "console.h"

typedef enum { IDLE, INITIAL_RELEASE, PRESS, RELEASE } Phase;
static struct {
    Phase phase;
    unsigned input, restore;
    int verified;
    uint32_t started, stable_since;
} check;

void KeyCheck_Init(int verified_input)
{
    check.phase = IDLE;
    check.verified = verified_input;
}

bool KeyCheck_Busy(void) { return check.phase != IDLE; }
int KeyCheck_Verified(void) { return check.verified; }

static void next(Phase phase, const char *label, uint32_t now)
{
    check.phase = phase;
    check.stable_since = now;
    Console_Print("KEY state=%s input=%u\r\n", label, check.input);
}

void KeyCheck_Begin(unsigned input, unsigned restore, uint32_t now)
{
    check.input = input;
    check.restore = restore;
    check.started = now;
    check.verified = -1;
    Board_KeyInput(input);
    next(INITIAL_RELEASE, "idle", now);
}

static void failed(const char *reason)
{
    check.phase = IDLE;
    Board_KeyInput(check.restore);
    Console_Print("ERR KEY reason=%s input=%u\r\n", reason, check.input);
}

void KeyCheck_Cancel(void)
{
    if (KeyCheck_Busy()) failed("canceled");
}

void KeyCheck_Poll(uint32_t now)
{
    if (!KeyCheck_Busy()) return;
    if (now - check.started >= 12000U) {
        failed(check.phase == PRESS ? "no_press" : "no_release");
        return;
    }
    if ((Board_ReadKeys() != 0) != (check.phase == PRESS)) {
        check.stable_since = now;
        return;
    }
    if (now - check.stable_since < (check.phase == INITIAL_RELEASE ? 200U : 80U)) return;
    if (check.phase == INITIAL_RELEASE) next(PRESS, "press", now);
    else if (check.phase == PRESS) next(RELEASE, "release", now);
    else {
        check.verified = (int)check.input;
        Board_KeyInput(check.restore);
        next(IDLE, "passed", now);
    }
}
