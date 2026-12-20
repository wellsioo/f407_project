#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32f407xx.h"

#if configTICK_RATE_HZ != 1000U
#error Board_Millis requires a 1 kHz FreeRTOS tick
#endif

#define LED_PIN (1U << 0)
#define KEY_PIN (1U << 13)
#define FAULT_FLASH_BASE  0x08060000UL
#define FAULT_FLASH_SLOTS 8192U
#define FAULT_MAGIC       0xA5U
#define FAULT_FLASH_KEY1  0x45670123UL
#define FAULT_FLASH_KEY2  0xCDEF89ABUL
#define FAULT_SR_ERRORS   (FLASH_SR_PGSERR | FLASH_SR_PGPERR | FLASH_SR_PGAERR | FLASH_SR_WRPERR | FLASH_SR_OPERR)
static uint32_t reset_flags;

static void clock_start(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;

    /* This board uses an 8 MHz crystal. Wait for it before starting the PLL. */
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY)) {}

    /* 8 MHz / 8 * 336 / 2 = 168 MHz; Q = 7 supplies the 48 MHz domain. */
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE | (8U << RCC_PLLCFGR_PLLM_Pos) |
                  (336U << RCC_PLLCFGR_PLLN_Pos) | (7U << RCC_PLLCFGR_PLLQ_Pos);
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}

    /* Configure flash and APB dividers before raising the core frequency. */
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_ICEN | FLASH_ACR_DCEN |
                 FLASH_ACR_PRFTEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_5WS) {}
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2)) |
                RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
    SystemCoreClockUpdate();
    configASSERT(SystemCoreClock == BOARD_CORE_HZ);
}

void Board_Init(void)
{
    const uint32_t key_field = 3U << (13U * 2U);
    reset_flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    clock_start();
    NVIC_SetPriorityGrouping(3U); /* Four preemption bits on STM32F407. */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_DBP;

    GPIOC->BSRR = LED_PIN;
    GPIOC->OTYPER &= ~LED_PIN;
    GPIOC->OSPEEDR &= ~3U;
    GPIOC->PUPDR &= ~3U;
    GPIOC->MODER = (GPIOC->MODER & ~3U) | 1U;
    GPIOC->PUPDR = (GPIOC->PUPDR & ~key_field) | (1U << 26);
    GPIOD->PUPDR = (GPIOD->PUPDR & ~key_field) | (1U << 26);
    GPIOC->MODER &= ~key_field;
    GPIOD->MODER &= ~key_field;
}

uint32_t Board_Millis(void) { return (uint32_t)xTaskGetTickCount(); }
uint32_t Board_ResetFlags(void) { return reset_flags; }

void Board_ToggleLed(void)
{
    GPIOC->BSRR = (GPIOC->ODR & LED_PIN) ? (LED_PIN << 16) : LED_PIN;
}

void Board_SetLed(bool on)
{
    /* Active-low LED on PC0. */
    GPIOC->BSRR = on ? (LED_PIN << 16) : LED_PIN;
}

static uint8_t fault_checksum(const uint32_t w[4])
{
    uint32_t acc = (w[0] & 0xFFFFUL) ^ w[1] ^ w[2] ^ w[3];
    acc = (acc & 0xFFFFUL) ^ (acc >> 16);
    acc = (acc & 0xFFUL) ^ (acc >> 8);
    return (uint8_t)acc;
}

static bool fault_valid(const uint32_t w[4])
{
    return (w[0] >> 24) == FAULT_MAGIC &&
           ((w[0] >> 16) & 0xFFUL) == fault_checksum(w);
}

static bool flash_slot_erased(const uint32_t slot[4])
{
    return slot[0] == 0xFFFFFFFFUL && slot[1] == 0xFFFFFFFFUL &&
           slot[2] == 0xFFFFFFFFUL && slot[3] == 0xFFFFFFFFUL;
}

static bool flash_unlock(void)
{
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = FAULT_FLASH_KEY1;
        FLASH->KEYR = FAULT_FLASH_KEY2;
    }
    return !(FLASH->CR & FLASH_CR_LOCK);
}

static void flash_wait(void)
{
    while (FLASH->SR & FLASH_SR_BSY) {}
}

void Board_FaultSave(const uint32_t words[4])
{
    const volatile uint32_t *base = (const volatile uint32_t *)FAULT_FLASH_BASE;
    uint32_t w[4];
    uint32_t prev[4];
    bool have_prev = false;
    unsigned i;
    w[0] = words[0];
    w[1] = words[1];
    w[2] = words[2];
    w[3] = words[3];
    PWR->CR |= PWR_CR_DBP;
    RTC->BKP0R = w[0];
    RTC->BKP1R = w[1];
    RTC->BKP2R = w[2];
    RTC->BKP3R = w[3];
    for (i = 0; i < FAULT_FLASH_SLOTS; ++i) {
        uint32_t cur[4];
        cur[0] = base[i * 4U + 0U];
        cur[1] = base[i * 4U + 1U];
        cur[2] = base[i * 4U + 2U];
        cur[3] = base[i * 4U + 3U];
        if (flash_slot_erased(cur)) break;
        if (fault_valid(cur)) {
            prev[0] = cur[0];
            prev[1] = cur[1];
            prev[2] = cur[2];
            prev[3] = cur[3];
            have_prev = true;
        }
    }
    if (have_prev && prev[0] == w[0] && prev[1] == w[1] && prev[2] == w[2] && prev[3] == w[3])
        return;
    if (i >= FAULT_FLASH_SLOTS) return;
    taskENTER_CRITICAL();
    if (flash_unlock()) {
        volatile uint32_t *dst = (volatile uint32_t *)(FAULT_FLASH_BASE + i * 16UL);
        unsigned k;
        flash_wait();
        FLASH->SR = FAULT_SR_ERRORS;
        FLASH->CR = (FLASH->CR & ~(FLASH_CR_PSIZE | FLASH_CR_SER | FLASH_CR_SNB)) |
                    FLASH_CR_PSIZE_1 | FLASH_CR_PG;
        for (k = 0; k < 4U; ++k) {
            dst[k] = w[k];
            flash_wait();
        }
        FLASH->CR &= ~FLASH_CR_PG;
        FLASH->CR |= FLASH_CR_LOCK;
    }
    taskEXIT_CRITICAL();
}

bool Board_FaultLoad(uint32_t words[4])
{
    const volatile uint32_t *base = (const volatile uint32_t *)FAULT_FLASH_BASE;
    uint32_t bkp[4], flash[4];
    bool bkp_ok, flash_ok = false;
    unsigned i;
    PWR->CR |= PWR_CR_DBP;
    bkp[0] = RTC->BKP0R;
    bkp[1] = RTC->BKP1R;
    bkp[2] = RTC->BKP2R;
    bkp[3] = RTC->BKP3R;
    bkp_ok = fault_valid(bkp);
    for (i = 0; i < FAULT_FLASH_SLOTS; ++i) {
        uint32_t cur[4];
        cur[0] = base[i * 4U + 0U];
        cur[1] = base[i * 4U + 1U];
        cur[2] = base[i * 4U + 2U];
        cur[3] = base[i * 4U + 3U];
        if (flash_slot_erased(cur)) break;
        if (fault_valid(cur)) {
            flash[0] = cur[0];
            flash[1] = cur[1];
            flash[2] = cur[2];
            flash[3] = cur[3];
            flash_ok = true;
        }
    }
    if (!bkp_ok && !flash_ok) return false;
    if (bkp_ok && (!flash_ok || (int16_t)((uint16_t)bkp[0] - (uint16_t)flash[0]) > 0)) {
        words[0] = bkp[0];
        words[1] = bkp[1];
        words[2] = bkp[2];
        words[3] = bkp[3];
        Board_FaultSave(bkp);
        return true;
    }
    words[0] = flash[0];
    words[1] = flash[1];
    words[2] = flash[2];
    words[3] = flash[3];
    return true;
}

void Board_FaultClear(void)
{
    const volatile uint32_t *base = (const volatile uint32_t *)FAULT_FLASH_BASE;
    PWR->CR |= PWR_CR_DBP;
    RTC->BKP0R = 0U;
    RTC->BKP1R = 0U;
    RTC->BKP2R = 0U;
    RTC->BKP3R = 0U;
    if (base[0] == 0xFFFFFFFFUL) return;
    taskENTER_CRITICAL();
    if (flash_unlock()) {
        flash_wait();
        FLASH->SR = FAULT_SR_ERRORS;
        FLASH->CR = (FLASH->CR & ~(FLASH_CR_PSIZE | FLASH_CR_PG | FLASH_CR_SNB)) |
                    FLASH_CR_PSIZE_1 | FLASH_CR_SER | (7UL << FLASH_CR_SNB_Pos);
        FLASH->CR |= FLASH_CR_STRT;
        flash_wait();
        FLASH->CR &= ~(FLASH_CR_SER | FLASH_CR_SNB);
        FLASH->CR |= FLASH_CR_LOCK;
    }
    taskEXIT_CRITICAL();
}

uint8_t Board_ReadKeys(void)
{
    return (uint8_t)(((GPIOC->IDR & KEY_PIN) ? 0U : 1U) |
                     ((GPIOD->IDR & KEY_PIN) ? 0U : 2U));
}
