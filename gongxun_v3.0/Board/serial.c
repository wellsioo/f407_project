#include "serial.h"
#include "runtime.h"
#include "board.h"
#include "gpio.h"

typedef struct {
    USART_TypeDef *uart;
    GPIO_TypeDef *tx_port, *rx_port;
    uint8_t tx_pin, rx_pin;
    uint8_t af;
    IRQn_Type irq;
} Route;

static const Route routes[PORT_COUNT] = {
    {USART1, GPIOA, GPIOA, 9,  10, 7, USART1_IRQn},
    {USART2, GPIOD, GPIOD, 5,  6,  7, USART2_IRQn},
    {USART3, GPIOD, GPIOD, 8,  9,  7, USART3_IRQn},
    {UART4,  GPIOC, GPIOC, 10, 11, 8,  UART4_IRQn},
    {UART5,  GPIOC, GPIOD, 12, 2,  8,  UART5_IRQn},
    {USART6, GPIOC, GPIOC, 6,  7,  8, USART6_IRQn}
};

/* Single producer/single consumer per ring. Leave one slot empty. */
#define RING_SIZE 1024U
#define MASK (RING_SIZE - 1U)
typedef struct {
    uint8_t rx[RING_SIZE], tx[RING_SIZE];
    volatile uint16_t rx_in, rx_out, tx_in, tx_out;
    volatile bool fault;
    volatile PortStats stats;
} Channel;

static Channel channels[PORT_COUNT];

static void enable_clock(Port port)
{
    switch (port) {
    case PORT_DEBUG: RCC->APB2ENR |= RCC_APB2ENR_USART1EN; break;
    case PORT_QR:    RCC->APB1ENR |= RCC_APB1ENR_USART2EN; break;
    case PORT_MOTOR: RCC->APB1ENR |= RCC_APB1ENR_USART3EN; break;
    case PORT_AUX:   RCC->APB1ENR |= RCC_APB1ENR_UART4EN; break;
    case PORT_UART5: RCC->APB1ENR |= RCC_APB1ENR_UART5EN; break;
    case PORT_IMU:   RCC->APB2ENR |= RCC_APB2ENR_USART6EN; break;
    default: break;
    }
}

static bool configure(Port port, uint32_t baud, bool transmit)
{
    const Route *r;
    Channel *c;
    uint32_t div, pclk;
    if ((unsigned)port >= PORT_COUNT || baud < 1200U || baud > 1000000U) return false;
    r = &routes[port];
    c = &channels[port];
    if (c->stats.baud == baud && Serial_CanWrite(port) == transmit) return true;
    pclk = (port == PORT_DEBUG || port == PORT_IMU) ?
           BOARD_PCLK2_HZ : BOARD_PCLK1_HZ;
    div = (pclk + baud / 2U) / baud;
    if (div < 16U || div > 65535U) return false;
    if (c->stats.baud && (r->uart->CR1 & USART_CR1_TE) &&
        !(r->uart->SR & USART_SR_TC)) return false;
    if (c->tx_in != c->tx_out) return false;

    Runtime_Lock(); /* Shared GPIO and RCC read-modify-write during port setup. */
    NVIC_DisableIRQ(r->irq);
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN;
    (void)RCC->AHB1ENR;
    enable_clock(port);
    (void)RCC->APB1ENR;
    (void)RCC->APB2ENR;
    r->uart->CR1 = 0U;
    r->uart->CR2 = 0U;
    r->uart->CR3 = 0U;
    r->uart->BRR = div; /* oversampling by 16, 8N1 */
    c->rx_out = c->rx_in = 0U;
    c->fault = false;
    c->stats.baud = baud;
    if (transmit)
        Gpio_Alternate(r->tx_port, r->tx_pin, r->af, 1U, 2U);
    else if (port == PORT_QR && (r->tx_port->MODER & (3U << (2U*r->tx_pin))))
        r->tx_port->MODER &= ~(3U << (2U*r->tx_pin));
    Gpio_Alternate(r->rx_port, r->rx_pin, r->af, 1U, 2U);
    (void)r->uart->SR;
    (void)r->uart->DR;
    NVIC_ClearPendingIRQ(r->irq);
    NVIC_SetPriority(r->irq, port == PORT_DEBUG ? 7U : 5U);
    r->uart->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_RXNEIE |
        (transmit ? USART_CR1_TE : 0U);
    NVIC_EnableIRQ(r->irq);
    Runtime_Unlock();
    return true;
}

bool Serial_CanWrite(Port port)
{
    return (unsigned)port < PORT_COUNT && (routes[port].uart->CR1 & USART_CR1_TE) != 0U;
}

bool Serial_Open(Port port, uint32_t baud)
{
    return configure(port, baud, port != PORT_IMU && port != PORT_QR);
}

bool Serial_OpenScreen(Port port, uint32_t baud)
{
    return (port == PORT_SCREEN || port == PORT_QR) && configure(port, baud, true);
}

bool Serial_RxFault(Port port)
{
    Channel *c;
    if ((unsigned)port >= PORT_COUNT) return false;
    c = &channels[port];
    if (!c->fault) return false;
    NVIC_DisableIRQ(routes[port].irq);
    c->rx_out = c->rx_in;
    c->fault = false;
    NVIC_EnableIRQ(routes[port].irq);
    return true;
}

bool Serial_Read(Port port, uint8_t *byte)
{
    Channel *c;
    if ((unsigned)port >= PORT_COUNT || !byte) return false;
    c = &channels[port];
    if (c->fault || c->rx_out == c->rx_in) return false;
    __DMB();
    *byte = c->rx[c->rx_out];
    __DMB();
    c->rx_out = (c->rx_out + 1U) & MASK;
    return true;
}

bool Serial_TxIdle(Port port)
{
    if ((unsigned)port >= PORT_COUNT) return false;
    return channels[port].tx_in == channels[port].tx_out &&
           (routes[port].uart->SR & USART_SR_TC) != 0U;
}

bool Serial_Write(Port port, const uint8_t *data, uint16_t length)
{
    uint16_t i, head;
    Channel *c;
    if ((unsigned)port >= PORT_COUNT || !length || !data) return false;
    c = &channels[port];
    head = c->tx_in;
    if (!Serial_CanWrite(port) ||
        !c->stats.baud || length > ((c->tx_out - head - 1U) & MASK)) {
        c->stats.tx_rejected++;
        return false;
    }
    for (i = 0; i < length; ++i) {
        c->tx[head] = data[i];
        head = (head + 1U) & MASK;
    }
    __DMB();
    c->tx_in = head;
    routes[port].uart->CR1 |= USART_CR1_TXEIE;
    return true;
}

PortStats Serial_Stats(Port port)
{
    PortStats zero = {0};
    if ((unsigned)port >= PORT_COUNT) return zero;
    return channels[port].stats;
}

static void interrupt_service(Port port)
{
    USART_TypeDef *u = routes[port].uart;
    Channel *c = &channels[port];
    uint32_t status = u->SR;
    const uint32_t errors = USART_SR_FE | USART_SR_NE | USART_SR_ORE | USART_SR_PE;
    if (status & (USART_SR_RXNE | errors)) {
        uint8_t b = (uint8_t)u->DR; /* SR then DR clears RXNE/error flags */
        uint16_t next = (c->rx_in + 1U) & MASK;
        if (status & errors) {
            c->fault = true;
            c->stats.rx_errors++;
        } else if (next == c->rx_out) {
            c->fault = true;
            c->stats.rx_dropped++;
        } else {
            c->rx[c->rx_in] = b;
            __DMB();
            c->rx_in = next;
            c->stats.rx_bytes++;
        }
    }
    if ((status & USART_SR_TXE) && (u->CR1 & USART_CR1_TXEIE)) {
        if (c->tx_out == c->tx_in) {
            u->CR1 &= ~USART_CR1_TXEIE;
        } else {
            __DMB();
            u->DR = c->tx[c->tx_out];
            c->tx_out = (c->tx_out + 1U) & MASK;
            c->stats.tx_bytes++;
        }
    }
}

void USART1_IRQHandler(void) { interrupt_service(PORT_DEBUG); }
void USART2_IRQHandler(void) { interrupt_service(PORT_QR); }
void USART3_IRQHandler(void) { interrupt_service(PORT_MOTOR); }
void UART4_IRQHandler(void)  { interrupt_service(PORT_AUX); }
void UART5_IRQHandler(void)  { interrupt_service(PORT_UART5); }
void USART6_IRQHandler(void) { interrupt_service(PORT_IMU); }
