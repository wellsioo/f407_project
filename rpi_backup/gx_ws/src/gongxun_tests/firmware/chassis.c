
/**
 * @file
 * @brief 麦克纳姆轮里程计和离线速度帧构造。
 */
#include "chassis.h"
#include <math.h>
#include <string.h>
#define PI_F 3.14159265358979323846f

/**
 * @brief 归一化角度。
 *
 * @param[in]  a  角度，度
 *
 * @return 范围为左闭右开负 180 至 180 度
 */
static float wrap(float a) {
    return a - 360.f * floorf((a + 180.f) / 360.f);
}

/**
 * @brief 清空旧状态并设置初始位姿。
 *
 * @param[in,out]  s    底盘状态
 * @param[in]      g    机械参数
 * @param[in]      x    场地 X，mm
 * @param[in]      y    场地 Y，mm
 * @param[in]      deg  顺时针航向，度
 *
 * @return 参数有效返回 1
 */
int ch_home(Chassis *s, Geometry g, float x, float y, float deg) {
    memset(s, 0, sizeof *s);
    if (!(x >= 0 && x <= 2400 && y >= 0 && y <= 2400 && isfinite(deg) && g.diameter > 0 &&
          g.gear > 0 && g.lever > 0 && g.lateral > 0))
        return 0;
    for (int i = 0; i < 4; i++)
        if (g.sign[i] * g.sign[i] != 1)
            return 0;
    if (g.gyro_sign * g.gyro_sign != 1)
        return 0;
    s->cfg = g;
    s->x = x;
    s->y = y;
    s->heading = wrap(deg);
    s->ready = 1;
    return 1;
}

/**
 * @brief 解码电机位置应答。
 *
 * @param[in]   b   八字节应答
 * @param[in]   id  电机地址 1 至 4
 * @param[out]  v   有符号位置，0.1 度
 *
 * @return 帧匹配返回 1
 */
int ch_position(const uint8_t b[8], uint8_t id, int64_t *v) {
    if (id < 1 || id > 4 || b[0] != id || b[1] != 0x36 || b[2] > 1 || b[7] != 0x6b)
        return 0;
    int64_t n = 0;
    for (int i = 3; i < 7; i++)
        n = n * 256 + b[i];
    *v = b[2] ? -n : n;
    return 1;
}

/**
 * @brief 记录航向采样。
 *
 * @param[in,out]  s    底盘状态
 * @param[in]      yaw  百分之一度
 * @param[in]      ms   采样时刻，ms
 */
void ch_imu(Chassis *s, int32_t yaw, uint32_t ms) {
    s->yaw = yaw;
    s->gyro_ms = ms;
    s->gyro_ok = 1;
}

/**
 * @brief 建立基准后若陀螺仪或里程计超过 150 ms 未更新则撤销就绪状态。
 *
 * @param[in,out]  s   底盘状态
 * @param[in]      ms  当前时刻，ms
 *
 * @return 基准存在且就绪时为真
 */
int ch_valid(Chassis *s, uint32_t ms) {
    if (s->baseline && (ms - s->gyro_ms > 150 || ms - s->fix_ms > 150))
        s->ready = 0;
    return s->ready && s->baseline;
}

/**
 * @brief 撤销定位并增加错误计数。
 *
 * @param[in,out]  s  底盘状态
 *
 * @return 固定返回零
 */
static int reject(Chassis *s) {
    s->ready = 0;
    s->errors++;
    return 0;
}

/**
 * @brief 首次建立基准，后续按中间航向积分轮位移。
 *
 * @param[in,out]  s   已填入四轮原始位置的状态
 * @param[in]      ms  当前时刻，ms
 *
 * @return 更新成功返回 1
 */
int ch_step(Chassis *s, uint32_t ms) {
    s->cycles++;
    ch_valid(s, ms);
    if (!s->ready || !s->gyro_ok || ms - s->gyro_ms > 150)
        return 0;
    Geometry *g = &s->cfg;
    float yaw = g->gyro_sign * s->yaw * .01f;
    if (!s->baseline) {
        s->origin = s->heading - yaw;
        s->baseline = 1;
    } else {
        float d[4], dt = (ms - s->fix_ms) * .001f;
        if (dt <= 0)
            return reject(s);
        for (int i = 0; i < 4; i++) {
            d[i] =
                (s->raw[i] - s->prev[i]) * g->sign[i] * PI_F * g->diameter / (3600.f * g->gear);
            if (fabsf(d[i]) > 3000.f * dt + 12.f)
                return reject(s);
        }
        float f = (d[0] + d[1] + d[2] + d[3]) * .25f;
        float r = (d[0] - d[1] - d[2] + d[3]) * .25f * g->lateral;
        s->wheel_deg = (d[0] - d[1] + d[2] - d[3]) * 45.f / (PI_F * g->lever);
        float dh = wrap(yaw + s->origin - s->heading);
        if (fabsf(dh) > 720.f * dt + 12.f)
            return reject(s);
        float mid = (s->heading + .5f * dh) * PI_F / 180.f;
        s->dx = f * cosf(mid) - r * sinf(mid);
        s->dy = f * sinf(mid) + r * cosf(mid);
        s->x += s->dx;
        s->y += s->dy;
        s->heading = wrap(s->heading + dh);
        if (!(s->x >= 0 && s->x <= 2400 && s->y >= 0 && s->y <= 2400))
            return reject(s);
    }
    memcpy(s->prev, s->raw, sizeof s->prev);
    s->fix_ms = ms;
    return 1;
}

/**
 * @brief 计算四轮转速。
 *
 * @param[in]   g    机械参数
 * @param[in]   f    前向速度，mm/s
 * @param[in]   r    右向速度，mm/s
 * @param[in]   w    顺时针角速度，rad/s
 * @param[out]  rpm  左前、右前、左后、右后电机转速，转每分
 */
void ch_inverse(const Geometry *g, float f, float r, float w, float rpm[4]) {
    r /= g->lateral;
    float k = w * g->lever;
    float v[4] = {f + r + k, f - r - k, f - r + k, f + r - k};
    for (int i = 0; i < 4; i++)
        rpm[i] = g->sign[i] * v[i] * 60.f * g->gear / (PI_F * g->diameter);
}

/* Offline frame construction only. No transmit or sync trigger. */

/**
 * @brief 仅构造速度帧，不发送或触发同步。
 *
 * @param[in]   id   地址 1 至 4
 * @param[in]   rpm  有符号转速，转每分
 * @param[in]   acc  非零加速度编码
 * @param[out]  b    九字节输出
 *
 * @return 编码成功返回 1
 */
int ch_speed(uint8_t id, float rpm, uint16_t acc, uint8_t b[9]) {
    if (!isfinite(rpm) || fabsf(rpm) > 3230.4f || !acc || id < 1 || id > 4)
        return 0;
    unsigned v = (unsigned)lroundf(fabsf(rpm) * 10.f);
    uint8_t a[9] = {id, 0xf6, rpm < 0, acc >> 8, acc, v >> 8, v, 1, 0x6b};
    memcpy(b, a, 9);
    return 1;
}
