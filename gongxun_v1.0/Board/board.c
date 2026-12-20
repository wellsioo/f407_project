#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32f407xx.h"

#if configTICK_RATE_HZ != 1000U
#error Board_Millis requires a 1 kHz FreeRTOS tick
#endif

#define LED_PIN (1U << 0)
#define KEY_PIN (1U << 13)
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
    (void)RCC->AHB1ENR;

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

uint8_t Board_ReadKeys(void)
{
    return (uint8_t)(((GPIOC->IDR & KEY_PIN) ? 0U : 1U) |
                     ((GPIOD->IDR & KEY_PIN) ? 0U : 2U));
}
