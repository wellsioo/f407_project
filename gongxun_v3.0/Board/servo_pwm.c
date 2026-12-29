#include "servo_pwm.h"
#include "board.h"
#include "gpio.h"
#include "runtime.h"

typedef struct {
    TIM_TypeDef *timer;
    uint8_t pin, channel;
    uint16_t lower_us, upper_us;
} Socket;

/* PB4/5 共用 TIM3，PB6/7 共用 TIM4。U17 的 GND 与其他口方向不同。 */
static Socket sockets[PWM_COUNT] = {
    {TIM3, 4, 1, 0, 0}, {TIM3, 5, 2, 0, 0},
    {TIM4, 6, 1, 0, 0}, {TIM4, 7, 2, 0, 0}
};
static uint8_t active;
static uint16_t last_us[PWM_COUNT];
static bool timed;
static uint32_t started, radar_since, radar_duration;
bool Servo_RadarClear(uint16_t width, uint32_t wait_ms)
{
    Runtime_Lock();
    uint32_t elapsed=(active & (1U<<PWM_RADAR)) ? Board_Millis()-radar_since : radar_duration;
    bool ok=!last_us[PWM_RADAR] || (last_us[PWM_RADAR]==width && elapsed>=wait_ms);
    Runtime_Unlock();
    return ok;
}

void Servo_Configure(PwmPort port, uint16_t low, uint16_t high)
{
    uint16_t minimum = port == PWM_TRAY ? SERVO_TRAY_MIN_US : SERVO_MIN_US;
    if ((unsigned)port >= PWM_COUNT || low < minimum || high > SERVO_MAX_US || low >= high)
        return;
    Runtime_Lock();
    sockets[port].lower_us = low;
    sockets[port].upper_us = high;
    Runtime_Unlock();
}

void Servo_LockAll(void)
{
    unsigned i;
    Runtime_Lock();
    for (i = 0; i < PWM_COUNT; ++i)
        sockets[i].lower_us = sockets[i].upper_us = 0;
    Runtime_Unlock();
}

bool Servo_Busy(void) { return active != 0; }
bool Servo_TimedBusy(void) { return timed; }

uint8_t Servo_Readback(uint16_t us[PWM_COUNT])
{
    unsigned i;
    uint8_t mask;
    Runtime_Lock();
    for (i = 0; i < PWM_COUNT; ++i) us[i] = last_us[i];
    mask = active;
    Runtime_Unlock();
    return mask;
}

void Servo_Stop(void)
{
    unsigned i;
    Runtime_Lock();
    for (i = 0; i < PWM_COUNT; ++i) {
        if (active & (1U << i)) {
            const Socket *s = &sockets[i];
            s->timer->CCER = 0;
            s->timer->CR1 = 0;
            GPIOB->MODER &= ~(3U << (2U * s->pin));
        }
    }
    if (active & (1U<<PWM_RADAR)) radar_duration=Board_Millis()-radar_since;
    active = 0;
    timed = false;
    Runtime_Unlock();
}

static void init_timer(TIM_TypeDef *t)
{
    Runtime_Lock();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    RCC->APB1ENR |= t == TIM3 ? RCC_APB1ENR_TIM3EN : RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;
    Runtime_Unlock();
    t->CR1 = 0;
    t->CCER = 0;
    t->PSC = (2U * BOARD_PCLK1_HZ / 1000000U) - 1U;
    t->ARR = 19999U; /* 50 Hz，每个计数为 1 µs */
    t->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE |
               TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2PE;
    t->CCR1 = t->CCR2 = 0;
    t->EGR = TIM_EGR_UG;
    t->CNT = 19999U;
}

bool Servo_Hold(PwmPort port, uint16_t us)
{
    const Socket *s;
    TIM_TypeDef *t;
    uint8_t pair;
    if ((unsigned)port >= PWM_COUNT || timed) return false;
    s = &sockets[port];
    if (!s->lower_us || us < s->lower_us || us > s->upper_us) return false;
    t = s->timer;
    pair = port < PWM_CN3 ? 3U : 12U;
    /* 同组第二路启用或更新脉宽时，保留另一路的计数和输出。 */
    if (!(active & pair)) init_timer(t);
    if (s->channel == 1) t->CCR1 = us;
    else t->CCR2 = us;
    Gpio_Alternate(GPIOB, s->pin, 2, 0, 0);
    t->CCER |= s->channel == 1 ? TIM_CCER_CC1E : TIM_CCER_CC2E;
    t->CR1 = TIM_CR1_CEN;
    Runtime_Lock();
    if (port==PWM_RADAR) radar_since=Board_Millis();
    last_us[port] = us;
    active |= (uint8_t)(1U << port);
    Runtime_Unlock();
    return true;
}

bool Servo_Pulse(PwmPort port, uint16_t us, uint32_t now)
{
    if (active || !Servo_Hold(port, us)) return false;
    timed = true;
    started = now;
    return true;
}

void Servo_Poll(uint32_t now)
{
    if (timed && now - started >= 1000U) Servo_Stop();
}
