#include "board.h"
#include "flash_store.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32f407xx.h"

#if configTICK_RATE_HZ != 1000U
#error Board_Millis requires a 1 kHz FreeRTOS tick
#endif

#define LED_PIN (1U << 0)
#define FAULT_FLASH_SLOTS 8192U
#define FAULT_MAGIC       0xA5U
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
}

uint32_t Board_Millis(void) { return (uint32_t)xTaskGetTickCount(); }
uint32_t Board_ResetFlags(void) { return reset_flags; }

bool Board_PowerOn(void)
{
    /* 按复位键、程序重启和看门狗复位不能擅自把当前位置当作安装基准。 */
    return (reset_flags & RCC_CSR_PORRSTF) != 0U &&
        !(reset_flags & (RCC_CSR_SFTRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF));
}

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

void Board_FaultSave(const uint32_t words[4])
{
    const volatile uint32_t *base = FlashStore_Data(LOG_SECTOR);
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
    (void)FlashStore_Program(LOG_SECTOR, i * 4U, w, 4U);
}

bool Board_FaultLoad(uint32_t words[4])
{
    const volatile uint32_t *base = FlashStore_Data(LOG_SECTOR);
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
    const volatile uint32_t *base = FlashStore_Data(LOG_SECTOR);
    PWR->CR |= PWR_CR_DBP;
    RTC->BKP0R = 0U;
    RTC->BKP1R = 0U;
    RTC->BKP2R = 0U;
    RTC->BKP3R = 0U;
    if (base[0] == 0xFFFFFFFFUL) return;
    (void)FlashStore_Erase(LOG_SECTOR);
}

/* 3.2 s 硬件独立看门狗（高于 128 KiB Flash 擦除耗时），调试停机时冻结计数器。 */
void Board_WatchdogStart(void)
{
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    uint32_t started = Board_Millis();
    IWDG->KR = 0xCCCCU; /* 先启动 IWDG 及 LSI，再等待跨时钟域更新 */
    IWDG->KR = 0x5555U;
    IWDG->PR = 4U;      /* LSI (~32 kHz) / 64 = 500 Hz */
    IWDG->RLR = 1600U;  /* ~3.2 s */
    while (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) {
        if (Board_Millis() - started >= 50U) {
            __disable_irq();
            Board_EmergencyStop();
            NVIC_SystemReset();
        }
    }
    IWDG->KR = 0xAAAAU;
}

void Board_WatchdogFeed(void)
{
    IWDG->KR = 0xAAAAU;
}

/* 不依赖调度器或串口中断：直接关舵机 PWM，若 USART3 已开启则轮询发送 1..7 轴急停帧。 */
static void emergency_uart3_byte(uint8_t byte)
{
    uint32_t spin = 200000U;
    while (!(USART3->SR & USART_SR_TXE) && --spin) {}
    if (spin) USART3->DR = byte;
}

void Board_EmergencyStop(void)
{
    uint8_t id;
    if (RCC->APB1ENR & RCC_APB1ENR_TIM3EN) {
        TIM3->CCER = 0U;
        TIM3->CR1 = 0U;
    }
    if (RCC->APB1ENR & RCC_APB1ENR_TIM4EN) {
        TIM4->CCER = 0U;
        TIM4->CR1 = 0U;
    }
    if ((RCC->APB1ENR & RCC_APB1ENR_USART3EN) && (USART3->CR1 & USART_CR1_TE)) {
        USART3->CR1 &= ~USART_CR1_TXEIE;
        for (id = 1U; id <= 7U; ++id) {
            emergency_uart3_byte(id);
            emergency_uart3_byte(0xFEU);
            emergency_uart3_byte(0x98U);
            emergency_uart3_byte(0x00U);
            emergency_uart3_byte(0x6BU);
        }
        {
            uint32_t spin = 400000U;
            while (!(USART3->SR & USART_SR_TC) && --spin) {}
        }
    }
}

void HardFault_Handler(void)
{
    __disable_irq();
    Board_EmergencyStop();
    for (;;) {}
}

void MemManage_Handler(void) { HardFault_Handler(); }
void BusFault_Handler(void)  { HardFault_Handler(); }
void UsageFault_Handler(void){ HardFault_Handler(); }
