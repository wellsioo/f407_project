#include "board.h"
#include "runtime.h"

#if defined(__CC_ARM)
/* This firmware has no debugger console and no process arguments. */
#pragma import(__use_no_semihosting)
char *_sys_command_string(char *cmd, int len) { (void)cmd; (void)len; return 0; }
void _sys_exit(int code) { (void)code; for (;;) {} }
void _ttywrch(int ch) { (void)ch; }
#endif

int main(void)
{
    Board_Init();
    Runtime_Start();
    return 1;
}
