/**
 * @file gx_recipes.h
 * @brief 单板直驱标定表。未测量的通道不得配置。
 */
#pragma once
#include <stdint.h>

/** @brief stepper 地址 5..7 或 PWM 通道 1..4。 */
typedef struct {
    uint8_t kind, channel;  /**< 1 X 协议位置控制，2 PWM。 */
    int32_t target;         /**< 电机绝对角度 0.1 度，或舵机脉宽 us。 */
    uint16_t speed, dwell;  /**< 电机 0.1 rpm，舵机等待 ms。 */
} GxPoint;

typedef struct {
    uint8_t op, lap, slot, ring, count;
    GxPoint points[20];
} GxRecipe;

typedef struct { int32_t low, high; } GxRange;
#define GX_USE_CALIBRATION 0
#if GX_USE_CALIBRATION
#include "gx_calibration.h"
#else
extern uint8_t gx_radar_channel;
#define GX_RADAR_CHANNEL gx_radar_channel
extern GxRange axis_limits[4], pwm_limits[4];
extern GxRecipe recipes[62];
#endif
