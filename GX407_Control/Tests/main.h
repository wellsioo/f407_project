#pragma once
#include <stdint.h>
typedef struct { int gState; } UART_HandleTypeDef;
#define HAL_UART_STATE_READY 0
#define HAL_OK 0
uint32_t HAL_GetTick(void);
int HAL_UART_Transmit_IT(UART_HandleTypeDef*,uint8_t*,uint16_t);
