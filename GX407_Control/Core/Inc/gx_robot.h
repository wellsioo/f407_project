/**
 * @file gx_robot.h
 * @brief 2027 总装机械参数。长度 mm，回转角度 °，PWM 脉宽 μs。
 */
#pragma once
#include <stdint.h>
#include "gx_motor_ids.h"

/** @brief 串口电机。速度为 0.1 rpm，零位及软限位为电机轴 0.1°。 */
typedef struct {
    uint8_t id;
    int8_t direction;
    uint16_t speed;
    int32_t zero, low, high;
} GxAxis;

typedef struct { float lift_mm, yaw_deg, reach_mm; } GxPose;
typedef struct { uint8_t channel; uint16_t low, high, wait_ms; } GxServo;

/** @brief 升降向上为正，前后轴伸出为正。每组 3 个点按槽号或环号排列。 */
typedef struct {
    uint8_t verified;
    GxAxis lift, yaw, reach;
    float lift_mm_per_rev, yaw_ratio, reach_ratio;
    float clear_mm, retract_mm, park_deg;
    GxServo gripper, tray;
    uint8_t radar_channel;
    uint16_t open_us, close_us, slot_us[3];
    GxPose raw, slot[3], process[3], store[3], stack[3];
} GxRobot;

extern const GxRobot gx_measured;
extern volatile uint8_t gx_profile_ready;
/** @brief 仅在上电阶段构造轨迹，不发送任何运动命令。 */
int gx_robot_init(const GxRobot *robot);
