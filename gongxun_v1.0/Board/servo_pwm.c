#include "servo_pwm.h"
#include "board.h"
#include "gpio.h"
#include "runtime.h"
#include <stddef.h>

/* Single-channel bench pulses. The timers are dedicated to this driver.
 * Fill lower/upper limits in microseconds ONLY after checking the servo.
 * 0,0 disables a socket. The harness for U17 has a different pin order. */
typedef struct {
    TIM_TypeDef *timer;
    uint8_t pin, channel;
    uint16_t lower_us, upper_us;
} Socket;

static const Socket sockets[PWM_COUNT] = {
    {TIM3, 4, 1, 0, 0}, /* CN2  */
    {TIM3, 5, 2, 0, 0}, /* CN13 */
    {TIM4, 6, 1, 0, 0}, /* CN3  */
    {TIM4, 7, 2, 0, 0}  /* U17  */
};
static const Socket *active;
static uint32_t started;

void Servo_Stop(void)
{
    if (active) {
        active->timer->CCER = 0U;
        active->timer->CR1 = 0U;
        GPIOB->MODER &= ~(3U << (active->pin * 2U));
        active = NULL;
    }
}

bool Servo_Pulse(PwmPort port, uint16_t us, uint32_t now)
{
    const Socket *s;
    TIM_TypeDef *t;
    if ((unsigned)port >= PWM_COUNT || active) return false;
    s = &sockets[port];
    if (!s->lower_us || s->upper_us >= 20000U ||
        us < s->lower_us || us > s->upper_us) return false;

    Runtime_Lock();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    RCC->APB1ENR |= s->timer == TIM3 ? RCC_APB1ENR_TIM3EN : RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    Runtime_Unlock();
    t = s->timer;
    t->CR1 = 0U;
    t->CCER = 0U;
    /* APB1 prescaler /4, so TIM3/4 receive twice the APB1 clock. */
    t->PSC = (2U * BOARD_PCLK1_HZ / 1000000U) - 1U;
    t->ARR = 19999U;
    if (s->channel == 1U) {
        t->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE;
        t->CCR1 = us;
    } else {
        t->CCMR1 = TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2PE;
        t->CCR2 = us;
    }
    t->EGR = TIM_EGR_UG;
    t->CNT = 19999U;
    Gpio_Alternate(GPIOB, s->pin, 2U, 0U, 0U);
    t->CCER = s->channel == 1U ? TIM_CCER_CC1E : TIM_CCER_CC2E;
    t->CR1 = TIM_CR1_CEN;
    active = s;
    started = now;
    return true;
}

void Servo_Poll(uint32_t now)
{
    if (active && (uint32_t)(now - started) >= 1000U) Servo_Stop();
}
