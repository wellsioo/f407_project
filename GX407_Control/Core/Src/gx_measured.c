/** @file gx_measured.c
 *  @brief 实车参数入口。零值表示未录入。测试数据仅存在于 Tests 目录。
 */
#include "gx_robot.h"

const GxRobot gx_measured = {
    .verified = 0,
    .yaw_ratio = 60.0f / 20.0f, /* 20 齿主动、60 齿从动，装车后核实 */
    .yaw = {.id = GX_ARM_YAW},
    .lift = {.id = GX_ARM_LIFT},
    .reach = {.id = GX_ARM_REACH},
    .lift_mm_per_rev = 0, .reach_ratio = 0,
    .clear_mm = 0, .retract_mm = 0, .park_deg = 0,
    .gripper = {0}, .tray = {0}, .radar_channel = 0,
    .open_us = 0, .close_us = 0, .slot_us = {0},
    .raw = {0,0,0}, .slot = {{0,0,0},{0,0,0},{0,0,0}}, .process = {{0,0,0},{0,0,0},{0,0,0}},
    .store = {{0,0,0},{0,0,0},{0,0,0}}, .stack = {{0,0,0},{0,0,0},{0,0,0}}
};

