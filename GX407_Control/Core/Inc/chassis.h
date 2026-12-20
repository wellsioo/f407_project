/** @file
 * @brief 车体坐标以向前为正 X、向右为正 Y，顺时针为正航向。
 */
#pragma once
#include <stdint.h>
#include "gx_motor_ids.h"
/* FL FR RL RR. Body +X forward, +Y right, positive yaw clockwise. */
/**
 * @brief 轮径和力臂单位为 mm，轮序为左前、右前、左后、右后。
 */
typedef struct {
 float diameter,gear,lever,lateral;
 int8_t sign[4],gyro_sign;
} Geometry;
/** @brief 2027 总装，轴距 216 mm，轮体中面间距约 213.134 mm。
 *  @warning 力臂近似值 214.567 mm。轮径、接地中心、轮向和横移系数待实测。
 */
#define BENCH_GEOMETRY {76.f,1.f,214.567f,1.f,{1,-1,1,-1},-1}
/**
 * @brief 里程计状态。位置单位为 mm，heading 为度，yaw 为百分之一度。
 */
typedef struct {
 Geometry cfg;
 int64_t raw[4],prev[4];
 float x,y,heading,origin,dx,dy,wheel_deg;
 int32_t yaw;
 uint32_t gyro_ms,fix_ms,errors,cycles;
 uint8_t gyro_ok,baseline,ready;
} Chassis;
int ch_home(Chassis*,Geometry,float,float,float);
int ch_position(const uint8_t frame[8],uint8_t id,int64_t *value);
void ch_imu(Chassis*,int32_t centideg,uint32_t ms);
int ch_step(Chassis*,uint32_t ms);
int ch_valid(Chassis*,uint32_t ms);
void ch_inverse(const Geometry*,float forward,float right,float clockwise_rad_s,float motor_rpm[4]);
int ch_speed(uint8_t id,float rpm,uint16_t accel,uint8_t out[9]);

