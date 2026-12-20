
/**
 * @file
 * @brief 雷达协议回归测试。
 */
#include "core.hpp"
#include <fstream>
#include <iostream>

using namespace gx;
#define CHECK(v)                                                                               \
    if (!(v)) {                                                                                \
        std::cerr << "Failed line " << __LINE__ << "\n";                                       \
        return 1;                                                                              \
    }

/**
 * @brief 检查录制数据解码、缺片和损坏帧。
 *
 * @param[in]  argc  参数数量
 * @param[in]  argv  第二项为录制文件路径
 *
 * @return 成功返回 0
 */
int main(int argc, char **argv) {
    CHECK(argc == 2);
    CHECK(wire(1, 0) == B({6, 76, 82, 6, 1, 1, 1, 1, 1, 3, 173, 248, 0}));
    Decoder d;
    Cloud cl;
    unsigned total = 0, n = 0;
    std::ifstream file(argv[1]);
    std::string s;
    while (file >> s) {
        for (size_t i = 0; i < s.size(); i += 2)
            d.feed(std::stoi(s.substr(i, 2), nullptr, 16), [&](int t, B b) {
                if (t >= 132 && t <= 134 && cl.add(t, b)) {
                    n++;
                    total += cl.p.size();
                }
            });
    }
    CHECK(n == 42 && total == 1822 && d.bad == 0);
    auto bad = wire(1, 0);
    bad[1]++;
    for (auto x : bad)
        d.feed(x, [](int, B) {});
    CHECK(d.bad == 1);
    B head(14);
    head[10] = 1;
    cl.add(132, head);
    B end(9);
    end[4] = 1;
    CHECK(!cl.add(134, end));
    FP fp;
    bool good = false;
    auto f = reply(3, {315, 725}, true);
    f[2] = 1;
    f.resize(12);
    put(f, crc(f, 12));
    for (auto x : f)
        fp.feed(x, [&](P p, bool ok) {
            good = ok && p.x == 315 && p.y == 725;
        });
    CHECK(good);
    CHECK(plan({300, 300}, {2100, 2100}, {{1200, 1200}}, 220).size() > 2);
    CHECK(plan({300, 300}, {2100, 2100}, {{2100, 2100}}, 220).empty());
    std::cout << n << " rounds, " << total << " points, CRC, missing block, pose and path OK\n";
}
