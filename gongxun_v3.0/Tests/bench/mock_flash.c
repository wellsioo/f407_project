/* 仅用于 GCC 测试。真实硬件上没有此模块。 */
#include "mock_flash.h"
#include <assert.h>
#include <string.h>
static uint32_t memory[2][STORE_WORDS];
static int budget;
static bool initialized, erase_fault;
static unsigned writes, erases;

void MockFlash_Reset(void)
{
    memset(memory, 0xff, sizeof(memory));
    budget = -1;
    erase_fault = false;
    initialized = true;
    writes = erases = 0;
}

void MockFlash_CutAfter(int count) { budget = count; }
void MockFlash_EraseFailure(bool enable) { erase_fault = enable; }
unsigned MockFlash_Writes(void) { return writes; }
unsigned MockFlash_Erases(void) { return erases; }

static uint32_t *sector_data(unsigned sector)
{
    if (!initialized) MockFlash_Reset();
    /* 测试中若参数写进了故障区或代码扇区，立即报错。 */
    assert(sector == PROFILE_SECTOR_A || sector == PROFILE_SECTOR_B);
    return memory[sector-PROFILE_SECTOR_A];
}

void MockFlash_Flip(unsigned sector, unsigned word) { sector_data(sector)[word] ^= 1U; }
const volatile uint32_t *FlashStore_Data(unsigned sector) { return sector_data(sector); }
bool FlashStore_Program(unsigned sector, unsigned offset, const uint32_t *p, unsigned count)
{
    unsigned i;
    uint32_t *dst = sector_data(sector);
    assert(count && count <= STORE_WORDS && offset <= STORE_WORDS-count);
    for (i = 0; i < count; ++i) {
        if (budget == 0) return false;
        if (budget > 0) --budget;
        assert(dst[offset+i] == UINT32_MAX);
        dst[offset+i] = p[i];
        ++writes;
    }
    return true;
}

bool FlashStore_Erase(unsigned sector)
{
    if (erase_fault) return false;
    memset(sector_data(sector), 0xff, sizeof(memory[0]));
    ++erases;
    return true;
}
