
/**
 * @file
 * @brief F407 与树莓派协议互通测试。
 */
#include "core.hpp"
#include "field_link.h"
#include <cassert>
#include <iostream>

using namespace gx;

/**
 * @brief 检查帧校验、去重、超时、旋转和规划结果。
 *
 * @return 成功返回 0
 */
int main() {
    FP stream;
    B b(14);
    fp_pose(b.data(), 9, 250, 600, 18000, 1);
    int hits = 0;
    auto receive = [&](P p, bool valid) {
        assert(valid && p.x == 250 && p.y == 600 && p.q == 18000);
        ++hits;
    };
    for (auto c : B{0xff, 'F', 0, 1})
        stream.feed(c, receive);
    B bad = b;
    bad.back() ^= 1;
    for (auto c : bad)
        stream.feed(c, receive);
    assert(!hits);
    for (int repeat = 0; repeat < 2; ++repeat)
        for (auto c : b)
            stream.feed(c, receive);
    assert(hits == 1);
    FieldLink link{};
    fp_feed(&link, 11, 100);
    auto frame = reply(4, {777, 555}, true);
    for (auto c : frame)
        fp_feed(&link, c, 100);
    assert(fp_ready(&link, 101) && link.x == 777 && link.y == 555 && !fp_ready(&link, 400));
    frame[9] ^= 1;
    for (auto c : frame)
        fp_feed(&link, c, 401);
    assert(!fp_ready(&link, 402));
    auto p = rotate({0, 100}, -std::acos(-1.) / 2);
    assert(std::abs(p.x - 100) < 1e-6 && std::abs(p.y) < 1e-6);
    P a{300, 300}, g{2000, 2000};
    std::vector<P> wall;
    assert(plan(a, g, {}, 210).size() == 2);
    assert(plan(a, g, {{1000, 1000}}, 210).size() > 2);
    for (int y = 0; y <= 2400; y += 100)
        wall.push_back({1000, double(y)});
    assert(plan(a, g, wall, 210).empty() && plan(a, g, {g}, 210).empty());
    std::cout << "C firmware / C++ frames, timeout, yaw and planner OK\n";
}
