
/**
 * @file
 * @brief 仅供测试使用的 HAL 替身，不可用于实际 F407 固件。
 */

#pragma once
#include <stdint.h>
#define HAL_OK 0
#define HAL_UART_STATE_READY 0
#define __DMB() ((void)0)

typedef struct {
    int gState;
    uint8_t *rx;
} UART_HandleTypeDef;

uint32_t HAL_GetTick(void);
int HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, int);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *, uint8_t *, int);
int HAL_UART_AbortReceive(UART_HandleTypeDef *);
