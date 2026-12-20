#ifndef GX_MOCK_FLASH_H
#define GX_MOCK_FLASH_H
#include "flash_store.h"
void MockFlash_Reset(void);
void MockFlash_CutAfter(int words);
void MockFlash_EraseFailure(bool enable);
void MockFlash_Flip(unsigned sector, unsigned word);
unsigned MockFlash_Writes(void);
unsigned MockFlash_Erases(void);
#endif
