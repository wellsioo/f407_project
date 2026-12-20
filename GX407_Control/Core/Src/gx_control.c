/**
 * @file gx_control.c
 * @brief 场地坐标误差转为麦轮转速，保持给定航向。
 */
#include "gx_control.h"
#include <math.h>

volatile uint8_t gx_drive_enable, gx_arm_enable, gx_fault;

/// @brief 故障锁存。重新检查并复位后方可重新授权。
void gx_trip(void) {
    gx_fault = 1;
    gx_drive_enable = gx_arm_enable = 0;
}

/// @return 1 表示速度有效，0 表示到达，-1 表示无效参数。
int gx_velocity(const Chassis *c, const FieldLink *f, float rpm[4]) {
    const float rad = 0.01745329252f;
    float dx = f->x - c->x, dy = f->y - c->y;
    float a = c->heading * rad;
    float error = remainderf(f->angle * .01f - c->heading, 360.f);
    float d = hypotf(dx, dy);
    if (!isfinite(d) || !isfinite(error) || f->angle >= 36000) return -1;
    if (d < 10 && fabsf(error) < 1.5f) return 0;
    float k = d < 10 ? 0 : fminf(1.3f, 90.f/d);
    float w = fabsf(error) < 1.5f ? 0 : fmaxf(-.3f,fminf(.3f,1.5f*error*rad));
    ch_inverse(&c->cfg, k*(dx*cosf(a)+dy*sinf(a)),
               k*(dy*cosf(a)-dx*sinf(a)), w, rpm);
    float peak = 0;
    for (int i=0; i<4; ++i) {
        if (!isfinite(rpm[i])) return -1;
        peak = fmaxf(peak,fabsf(rpm[i]));
    }
    if (peak > 35) for (int i=0; i<4; ++i) rpm[i] *= 35/peak;
    return 1;
}
