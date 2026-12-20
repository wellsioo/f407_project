#pragma once
#include <stdint.h>
/* FL FR RL RR. Body +X forward, +Y right, positive yaw clockwise. */
typedef struct {
 float diameter,gear,lever,lateral;
 int8_t sign[4],gyro_sign;
} Geometry;
#define BENCH_GEOMETRY {76.f,1.f,214.55f,1.f,{1,-1,1,-1},-1}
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

