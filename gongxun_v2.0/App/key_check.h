#ifndef GX_KEY_CHECK_H
#define GX_KEY_CHECK_H
#include <stdbool.h>
#include <stdint.h>

/* 仅供调试任务调用。自检临时改输入，不改当前档案，也不进入待赛。 */
void KeyCheck_Init(int verified_input);
bool KeyCheck_Busy(void);
int KeyCheck_Verified(void);
void KeyCheck_Begin(unsigned input, unsigned restore, uint32_t now);
void KeyCheck_Poll(uint32_t now);
void KeyCheck_Cancel(void);
#endif
