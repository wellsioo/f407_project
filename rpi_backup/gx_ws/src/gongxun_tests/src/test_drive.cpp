
/**
 * @file
 * @brief 底盘位姿、逆运动学和速度编码测试。
 */
extern "C" {
#include "chassis.h"
}
#include <assert.h>
#include <stdio.h>
#include <math.h>
#define near(a, b) assert(fabsf((a) - (b)) < .02f)

/**
 * @brief 验证航向跨界、异常位移和反馈失效处理。
 *
 * @return 成功返回 0
 */
int main() {
    Geometry g = BENCH_GEOMETRY;
    Chassis s;
    uint8_t b[9] = {1, 0x36, 1, 0, 0, 14, 16, 0x6b};
    int64_t p;
    assert(ch_position(b, 1, &p) && p == -3600);
    assert(!ch_position(b, 2, &p));
    b[7] = 0;
    assert(!ch_position(b, 1, &p));
    assert(ch_speed(1, -12.3f, 300, b) && b[2] == 1 && b[3] == 1 && b[4] == 44 && b[6] == 123 &&
           b[7] == 1);
    float v[4];
    ch_inverse(&g, 76 * 3.14159265f, 0, 0, v);
    for (int i = 0; i < 4; i++)
        near(v[i], 60.f * g.sign[i]);
    assert(ch_home(&s, g, 500, 500, 0));
    assert(!ch_step(&s, 1));
    ch_imu(&s, 17900, 2);
    assert(ch_step(&s, 2));
    for (int i = 0; i < 4; i++)
        s.raw[i] = 3600 * g.sign[i];
    assert(ch_step(&s, 102));
    near(s.x, 738.761f);
    near(s.y, 500.f);
    for (int i = 0; i < 4; i++)
        s.raw[i] += g.sign[i] * ((i == 0 || i == 3) ? 3600 : -3600);
    ch_imu(&s, 17900, 202);
    assert(ch_step(&s, 202));
    near(s.y, 738.761f);
    ch_imu(&s, -17900, 222);
    assert(ch_step(&s, 222));
    near(s.heading, -2.f);
    assert(!ch_valid(&s, 400));
    ch_imu(&s, 0, 401);
    assert(!ch_step(&s, 402));
    assert(ch_home(&s, g, 200, 200, 90));
    ch_imu(&s, 0, 0);
    assert(ch_step(&s, 0));
    s.raw[0] = 999999;
    assert(!ch_step(&s, 10));
    assert(!s.ready);
    puts("PASS X42S feedback, sign, speed, forward, strafe, yaw wrap, stale and reset");
}
