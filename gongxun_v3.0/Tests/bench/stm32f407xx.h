/* Only for host tests. Register storage is backed by RAM. No MCU timing model. */
#ifndef GX_HOST_STM32F407XX_H
#define GX_HOST_STM32F407XX_H
#include <stdint.h>

typedef struct { uint32_t SR, DR, BRR, CR1, CR2, CR3; } USART_TypeDef;
typedef struct { uint32_t CR1, CCER, PSC, ARR, CCMR1, CCR1, CCR2, EGR, CNT; } TIM_TypeDef;
typedef struct { uint32_t MODER, OTYPER, OSPEEDR, PUPDR, AFR[2]; } GPIO_TypeDef;
typedef struct { uint32_t AHB1ENR, APB1ENR, APB2ENR; } RCC_TypeDef;
typedef enum { USART1_IRQn, USART2_IRQn, USART3_IRQn, UART4_IRQn, UART5_IRQn, USART6_IRQn } IRQn_Type;

extern USART_TypeDef usarts[6];
extern TIM_TypeDef timers[2];
extern GPIO_TypeDef gpios[4];
#define USART1 (&usarts[0])
#define USART2 (&usarts[1])
#define USART3 (&usarts[2])
#define UART4  (&usarts[3])
#define UART5  (&usarts[4])
#define USART6 (&usarts[5])
#define TIM3 (&timers[0])
#define TIM4 (&timers[1])
#define GPIOA (&gpios[0])
#define GPIOB (&gpios[1])
#define GPIOC (&gpios[2])
#define GPIOD (&gpios[3])

extern RCC_TypeDef rcc;
#define RCC (&rcc)
#define RCC_AHB1ENR_GPIOAEN (1U << 0)
#define RCC_AHB1ENR_GPIOBEN (1U << 1)
#define RCC_AHB1ENR_GPIOCEN (1U << 2)
#define RCC_AHB1ENR_GPIODEN (1U << 3)
#define RCC_APB1ENR_TIM3EN   (1U << 1)
#define RCC_APB1ENR_TIM4EN   (1U << 2)
#define RCC_APB1ENR_USART2EN (1U << 17)
#define RCC_APB1ENR_USART3EN (1U << 18)
#define RCC_APB1ENR_UART4EN  (1U << 19)
#define RCC_APB1ENR_UART5EN  (1U << 20)
#define RCC_APB2ENR_USART1EN (1U << 4)
#define RCC_APB2ENR_USART6EN (1U << 5)

#define USART_SR_PE    (1U<<0)
#define USART_SR_FE    (1U<<1)
#define USART_SR_NE    (1U<<2)
#define USART_SR_ORE   (1U<<3)
#define USART_SR_RXNE  (1U<<5)
#define USART_SR_TC    (1U<<6)
#define USART_SR_TXE   (1U<<7)
#define USART_CR1_RE     (1U<<2)
#define USART_CR1_TE     (1U<<3)
#define USART_CR1_RXNEIE (1U<<5)
#define USART_CR1_TXEIE  (1U<<7)
#define USART_CR1_UE     (1U<<13)
#define TIM_CCMR1_OC1M_1 (1U<<5)
#define TIM_CCMR1_OC1M_2 (1U<<6)
#define TIM_CCMR1_OC1PE  (1U<<3)
#define TIM_CCMR1_OC2M_1 (1U<<13)
#define TIM_CCMR1_OC2M_2 (1U<<14)
#define TIM_CCMR1_OC2PE  (1U<<11)
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC2E 16U
#define TIM_CR1_CEN 1U
#define TIM_EGR_UG 1U

#define __DMB() ((void)0)
#define NVIC_DisableIRQ(irq) ((void)(irq))
#define NVIC_EnableIRQ(irq) ((void)(irq))
#define NVIC_ClearPendingIRQ(irq) ((void)(irq))
#define NVIC_SetPriority(irq, prio) ((void)(irq))
#endif
