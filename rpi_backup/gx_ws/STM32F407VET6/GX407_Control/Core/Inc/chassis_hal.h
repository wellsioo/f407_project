/** @file
 * @brief 底盘串口中断及前台轮询接口。
 */
#pragma once
#include "main.h"
#include "chassis.h"
extern Chassis chassis;
extern uint32_t missing[4];
void Drive_Poll(void);
void Drive_Rx(UART_HandleTypeDef *h);
void Drive_Error(UART_HandleTypeDef *h);
int Drive_Home(Geometry g,float x,float y,float heading);
