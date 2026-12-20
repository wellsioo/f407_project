/** @file test.cpp
 *  @brief 离线模拟两轮任务及错误输入，无需 ROS 或硬件。
 */
#include "mission.hpp"
#include <iostream>
#include <stdexcept>

#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)

gx::Bytes frame(int ring, int color) {
    gx::Bytes b{0xaa, uint8_t(ring ? 6 : 10), uint8_t(ring ? 22 : 17),
                uint8_t(ring ? ring : color), 0, 100, 0, 200};
    if (!ring) b.insert(b.end(), 4, 0);
    uint8_t sum = 0;
    for (size_t i = 2; i < b.size(); ++i) sum += b[i];
    b.push_back(sum);
    return b;
}

int main() {
    const std::string code = "156+123+516+231";
    gx::Bytes qr{170,13,16,1,5,6,1,2,3,5,1,6,2,3,1,52};
    CHECK(gx::task_code(qr) == code);
    qr.back()++;
    CHECK(gx::task_code(qr).empty());
    CHECK(frame(3,0) == gx::Bytes({170,6,22,3,0,100,0,200,69}));
    for (auto bad : {"", "156+123", "156+123+516+221", "156+123+526+231",
                     "156+124+516+231", "056+123+506+231", "156-123+516+231"})
        CHECK(gx::plan(bad).empty());

    gx::Mission m(100,200);
    CHECK(m.start(code,0) && !m.start(code,1));
    int t = 0;
    std::string stack, process;
    while (auto s = m.current()) {
        auto n = m.sequence();
        if (s->action == "stack") stack += char('0'+s->ring);
        if (s->lap == 2 && s->action == "place") process += char('0'+s->ring);
        if (s->slot) {
            CHECK(!m.complete(n,true,t));
            auto b = frame(s->ring,s->color);
            for (int i=0; i<3; ++i) m.observe(b,t+=50);
            CHECK(m.ready());
            m.tick(t+=301);
            CHECK(!m.ready());
            for (int i=0; i<3; ++i) m.observe(frame(6,0),t+=50);
            CHECK(!m.ready());
            for (int i=0; i<3; ++i) m.observe(b,t+=50);
        }
        CHECK(m.complete(n,true,t));
        CHECK(!m.complete(n,true,t));
    }
    CHECK(m.state()=="done" && m.sequence()==38);
    CHECK(stack=="213" && process=="231");
    gx::Mission timeout, failure;
    CHECK(timeout.start(code,0) && failure.start(code,0));
    timeout.tick(30000);
    CHECK(timeout.state()=="fault" && !timeout.complete(1,true,30001));
    CHECK(!failure.complete(1,false,1) && failure.state()=="fault");

    int cases = 0;
    for (int a=1; a<=6; ++a) for (int b=a+1; b<=6; ++b)
        for (int c=b+1; c<=6; ++c) {
            std::string first{char('0'+a),char('0'+b),char('0'+c)};
            do {
                auto second = first;
                std::sort(second.begin(),second.end());
                do {
                    std::string base = "123";
                    do {
                        std::string work = "123";
                        do {
                            auto p = gx::plan(first+"+"+base+"+"+second+"+"+work);
                            CHECK(p.size()==37);
                            for (int j=0; j<3; ++j) {
                                CHECK(p[32+j].ring == base[first.find(second[j])]-'0');
                                CHECK(p[24+j].ring == work[j]-'0');
                            }
                            ++cases;
                        } while (std::next_permutation(work.begin(),work.end()));
                    } while (std::next_permutation(base.begin(),base.end()));
                } while (std::next_permutation(second.begin(),second.end()));
            } while (std::next_permutation(first.begin(),first.end()));
        }
    CHECK(cases==25920);
    std::cout << "PASS " << cases << " plans, 37 steps, process=" << process
              << " stack=" << stack << std::endl;
}
