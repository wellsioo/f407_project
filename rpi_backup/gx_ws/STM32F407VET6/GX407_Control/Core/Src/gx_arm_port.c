/**
 * @file gx_arm_port.c
 * @brief 单板 PWM 输出。PB4/5 用 TIM3，PB6/7 用 TIM4。
 * @warning 仅启用已选通道。禁止复用同一计时器或使用全 JTAG。
 */
#include "main.h"
#include "gx_control.h"

static uint8_t enabled;

int gx_pwm(uint8_t channel, uint16_t us) {
    if (channel<1 || channel>4 || us<500 || us>2500) return 0;
    if (HAL_RCC_GetPCLK1Freq()!=16000000u || (RCC->CFGR & RCC_CFGR_PPRE1)) return 0;
    int group=channel>2, second=(channel-1)&1;
    TIM_TypeDef *timer=group ? TIM4 : TIM3;
    uint8_t bit=1u<<(channel-1);
    if (!(enabled&bit)) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        if (group) { __HAL_RCC_TIM4_CLK_ENABLE(); }
        else { __HAL_RCC_TIM3_CLK_ENABLE(); }
        if (!(enabled & (group?12:3))) {
            timer->PSC=15;
            timer->ARR=19999;
            timer->CCMR1=(6u<<4)|(1u<<3)|(6u<<12)|(1u<<11);
            timer->EGR=TIM_EGR_UG;
            timer->CR1=TIM_CR1_ARPE|TIM_CR1_CEN;
        }
        GPIO_InitTypeDef pin={0};
        pin.Pin=1u<<(channel+3);
        pin.Mode=GPIO_MODE_AF_PP;
        pin.Speed=GPIO_SPEED_FREQ_LOW;
        pin.Alternate=group?GPIO_AF2_TIM4:GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOB,&pin);
        enabled|=bit;
    }
    if (second) timer->CCR2=us;
    else timer->CCR1=us;
    timer->CCER|=second?TIM_CCER_CC2E:TIM_CCER_CC1E;
    return 1;
}
