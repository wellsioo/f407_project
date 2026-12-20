#ifndef GX_SERIAL_H
#define GX_SERIAL_H
#include <stdint.h>
#include <stdbool.h>

/* USART1 H1, USART2 U12, USART3 parallel sockets, UART4 U14 (scoreboard),
 * UART5 U10 (Pi), USART6 attitude module. No port is opened implicitly. */
typedef enum {
    PORT_DEBUG, PORT_QR, PORT_MOTOR, PORT_AUX, PORT_UART5, PORT_IMU, PORT_COUNT
} Port;
#define PORT_PI      PORT_UART5  /* U10 PC12 TX / PD2 RX */
#define PORT_SCREEN  PORT_AUX    /* U14 PC10 TX / PC11 RX */
typedef struct {
    uint32_t baud, rx_bytes, tx_bytes, rx_errors, rx_dropped, tx_rejected;
} PortStats;

/* One task owns each port. TX queues a complete copy or nothing. */
bool Serial_Open(Port port, uint32_t baud);
/* U12 默认台架扫码只收。当确认改接串口屏后显式打开双向模式。 */
bool Serial_OpenScreen(Port port, uint32_t baud);
bool Serial_CanWrite(Port port);
bool Serial_Read(Port port, uint8_t *byte);
/* After an RX error discard the current backlog and reset the parser. */
bool Serial_RxFault(Port port);
bool Serial_TxIdle(Port port);
bool Serial_Write(Port port, const uint8_t *data, uint16_t length);
PortStats Serial_Stats(Port port);
#endif
