#ifndef GX_GPIO_H
#define GX_GPIO_H
#include "stm32f407xx.h"

/* Call with the GPIO clock enabled. Pin is an index from 0 to 15. */
static inline void Gpio_Alternate(GPIO_TypeDef *gpio, unsigned pin, unsigned af,
                                  unsigned pull, unsigned speed)
{
    const unsigned shift = pin * 2U;
    const unsigned af_shift = (pin % 8U) * 4U;
    const unsigned bank = pin / 8U;
    gpio->AFR[bank] = (gpio->AFR[bank] & ~(15U << af_shift)) | (af << af_shift);
    gpio->OTYPER &= ~(1U << pin);
    gpio->OSPEEDR = (gpio->OSPEEDR & ~(3U << shift)) | (speed << shift);
    gpio->PUPDR = (gpio->PUPDR & ~(3U << shift)) | (pull << shift);
    gpio->MODER = (gpio->MODER & ~(3U << shift)) | (2U << shift);
}
#endif
