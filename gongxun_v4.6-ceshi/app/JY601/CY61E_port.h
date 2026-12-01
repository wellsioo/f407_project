#ifndef CY61E_PORT_H
#define CY61E_PORT_H
#define CY61E_USE_SPL 0
#include "main.h"
#include "usart.h"
/* 如需更换串口，应同步修改 CubeMX .ioc 配置并重新生成。 */
#define CY61E_MODULE_UART (&huart2)
#define CY61E_PRINTF_UART (&huart3)
#endif
