/**
 * @file gx_recipes.h
 * @brief 单板直驱标定表。未测量的通道不得配置。
 */
#pragma once
#include <stdint.h>

/** @brief stepper 地址 5..8 或 PWM 通道 1..4。 */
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
#define GX_RADAR_CHANNEL 0
static const GxRange axis_limits[4]={{0,0}};  /* ID 5..8 */
static const GxRange pwm_limits[4]={{0,0}};   /* PB4、PB5、PB6、PB7 */

/** @brief op 1 取料，2 加工放，3 加工取，4 暂存，5 码垛，6 收臂。 */
static const GxRecipe recipes[] = {
    {0}  /* 空表禁止执行，测试数据不进入固件。 */
};
#endif
