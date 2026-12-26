/* RM0090，STM32F40x 扇区 5..7，每个 128 KiB。3.3 V 板按 32 位编程。
 * 单 Bank 擦写会暂停 Flash 取指。上层只在静止时保存或擦除，禁止在 ISR 调用。 */
#include "flash_store.h"
#include "board.h"
#include "stm32f407xx.h"
#include "FreeRTOS.h"
#include "task.h"

#define FLASH_ERRORS (FLASH_SR_PGSERR | FLASH_SR_PGPERR | FLASH_SR_PGAERR | \
                      FLASH_SR_WRPERR | FLASH_SR_OPERR)

const volatile uint32_t *FlashStore_Data(unsigned sector)
{
    if (sector < PROFILE_SECTOR_A || sector > LOG_SECTOR) return 0;
    return (const volatile uint32_t *)(0x08020000UL + (sector - 5U) * 0x20000UL);
}

static void wait_ready(void)
{
    while (FLASH->SR & FLASH_SR_BSY) {}
}

static bool begin_write(void)
{
    wait_ready();
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = 0x45670123UL;
        FLASH->KEYR = 0xCDEF89ABUL;
    }
    if (FLASH->CR & FLASH_CR_LOCK) return false;
    FLASH->SR = FLASH_ERRORS | FLASH_SR_EOP;
    return true;
}

static void end_write(void)
{
    uint32_t acr = FLASH->ACR;
    FLASH->CR = FLASH_CR_LOCK;
    /* 这些扇区只存数据。失效掉写前读到的空白缓存行，再从芯片回读。 */
    FLASH->ACR = acr & ~FLASH_ACR_DCEN;
    FLASH->ACR |= FLASH_ACR_DCRST;
    FLASH->ACR &= ~FLASH_ACR_DCRST;
    FLASH->ACR = acr;
    __DSB();
    __ISB();
}

bool FlashStore_Program(unsigned sector, unsigned offset, const uint32_t *data, unsigned count)
{
    volatile uint32_t *base = (volatile uint32_t *)FlashStore_Data(sector);
    bool ok;
    unsigned i;
    if (!base || !data || !count || offset >= STORE_WORDS || count > STORE_WORDS-offset)
        return false;
    Board_WatchdogFeed();
    taskENTER_CRITICAL();
    ok = begin_write();
    if (ok) {
        for (i = 0; i < count; ++i) {
            if (base[offset+i] != UINT32_MAX) { ok = false; break; }
            if (data[i] == UINT32_MAX) continue;
            FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
            base[offset+i] = data[i];
            __DSB();
            wait_ready();
            FLASH->CR &= ~FLASH_CR_PG;
            if (FLASH->SR & FLASH_ERRORS) { ok = false; break; }
        }
        end_write();
    }
    taskEXIT_CRITICAL();
    Board_WatchdogFeed();
    if (!ok) return false;
    for (i = 0; i < count; ++i)
        if (base[offset+i] != data[i]) return false;
    return true;
}

bool FlashStore_Erase(unsigned sector)
{
    const volatile uint32_t *base = FlashStore_Data(sector);
    bool ok;
    unsigned i;
    if (!base) return false;
    Board_WatchdogFeed();
    taskENTER_CRITICAL();
    ok = begin_write();
    if (ok) {
        FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos);
        FLASH->CR |= FLASH_CR_STRT;
        __DSB();
        wait_ready();
        ok = !(FLASH->SR & FLASH_ERRORS);
        end_write();
    }
    taskEXIT_CRITICAL();
    Board_WatchdogFeed();
    if (!ok) return false;
    for (i = 0; i < STORE_WORDS; ++i) if (base[i] != UINT32_MAX) return false;
    return true;
}
