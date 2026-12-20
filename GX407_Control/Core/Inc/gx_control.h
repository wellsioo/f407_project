/**
 * @file gx_control.h
 * @brief FP 执行协议和车体控制，坐标为 mm，角度为顺时针百分之一度。
 */
#pragma once
#include "chassis.h"
#include "field_link.h"

extern volatile uint8_t gx_drive_enable, gx_arm_enable, gx_fault;
extern FieldLink field_link;
extern uint16_t gx_arm_step;
extern uint8_t gx_arm_state;

int gx_velocity(const Chassis *c, const FieldLink *f, float rpm[4]);
int gx_recipes_ready(void);
extern volatile uint8_t gx_axis_homed;
int gx_pwm(uint8_t channel, uint16_t us);
void gx_arm_poll(const FieldLink *f, int allowed, int free_bus);
void gx_arm_byte(uint8_t b);
int gx_arm_busy(void);
void gx_trip(void);
void gx_motor_poll(uint32_t now, int bus_free);
void gx_motor_byte(uint8_t b);
int gx_motor_busy(void);
