// 直接从 rpi_backup 引入树莓派的解析器、任务和执行器。只模拟视觉、物理位姿和电机到位。
#include <executor.hpp>
#include "fp_session.h"
#include <iostream>
#include <stdexcept>

#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string("line ") + \
    std::to_string(__LINE__) + ": " #x); } while (0)

namespace {
using gx::B;
using gx::P;
constexpr double clearance = 260.;

FpFrame decode(const B& bytes)
{
    FpParser parser{};
    FpFrame frame{};
    CHECK(bytes.size() == FP_WIRE_SIZE);
    for (size_t i = 0; i < bytes.size(); ++i)
        CHECK(FpWire_Feed(&parser, bytes[i], &frame) == (i + 1 == bytes.size()));
    B echo(FP_WIRE_SIZE);
    FpWire_Encode(&frame, echo.data());
    CHECK(echo == bytes);
    return frame;
}

void check_wire()
{
    gx::Executor pi;
    const B command = pi.packet(3, 500, 600, 35999, true);
    CHECK(gx::crc(command, 12) == FpWire_Crc(command.data(), 12));
    FpParser parser{};
    FpFrame frame{};
    // 噪声、截断、坏 CRC 后应恢复到下一条完整指令。
    B broken = command;
    broken[7] ^= 1;
    broken.insert(broken.begin(), {'?', 'F', 'P', 3, 4});
    for (auto byte : broken) CHECK(!FpWire_Feed(&parser, byte, &frame));
    int accepted = 0;
    for (auto byte : command) if (FpWire_Feed(&parser, byte, &frame)) ++accepted;
    CHECK(accepted == 1 && frame.a == 500 && frame.b == 600 && frame.c == 35999);
    FpSession s{};
    FpSession_Init(&s, 0);
    CHECK(FpSession_Input(&s, &frame, 1, false) == FP_IGNORE);
    FpSession_Enable(&s, 10);
    CHECK(FpSession_Input(&s, &frame, 11, false) == FP_IGNORE);
    auto next = decode(pi.packet(3, 800, 900, 500, true));
    CHECK(FpSession_Input(&s, &next, 20, false) == FP_DRIVE);
    CHECK(FpSession_Input(&s, &frame, 100, true) == FP_IGNORE);
    CHECK(FpSession_Input(&s, &next, 200, true) == FP_IGNORE);
    auto advice = decode(gx::reply(12, {700, 800}, true));
    CHECK(FpSession_Input(&s, &advice, 310, true) == FP_ADVICE);
    FpSession_Tick(&s, 319);
    CHECK(!s.error);
    FpSession_Tick(&s, 320);
    CHECK(s.error && std::string(s.error) == "fp_lost" && !s.enabled);
    FpSession_Status(&s, &frame, 88, false);
    CHECK(frame.type == 5 && frame.flags == 4);
    FpSession_Enable(&s, 330);
    CHECK(!s.enabled);

    FpSession_Init(&s, 0);
    FpSession_Enable(&s, 0);
    auto pick = decode(pi.packet(4, 2, 1, 257, true));
    CHECK(FpSession_Input(&s, &pick, 10, false) == FP_ARM);
    auto changed = decode(pi.packet(4, 2, 2, 257, true));
    auto branch = s;
    CHECK(FpSession_Input(&branch, &changed, 50, false) == FP_ABORT);
    auto stop = decode(pi.abort());
    CHECK(FpSession_Input(&s, &stop, 60, false) == FP_ABORT);
    FpSession_ArmDone(&s, true);
    CHECK(!s.picked && s.arm_state == 3);
    std::cout << "PASS FP codec, noise recovery, advisory-only, stale traffic, 300 ms timeout, revoked arm\n";
}

void check_sequence_window()
{
    FpSession s{};
    FpFrame stop{65535,0,0,0,3,0};
    FpSession_Init(&s,0);
    CHECK(FpSession_Input(&s,&stop,1,false)==FP_IGNORE);
    CHECK(s.have_seq && s.last_ms==1);
    CHECK(FpSession_Input(&s,&stop,210,false)==FP_IGNORE);
    auto old=stop;
    old.seq=65534;
    CHECK(FpSession_Input(&s,&old,211,false)==FP_IGNORE);
    CHECK(s.last_seq==65535 && s.last_ms==1);
    FpSession_Enable(&s,220);
    FpFrame move{0,500,600,0,3,1};
    CHECK(FpSession_Input(&s,&move,221,false)==FP_DRIVE);
    CHECK(FpSession_Input(&s,&stop,222,true)==FP_IGNORE);
    CHECK(s.last_ms==221);

    FpSession_Init(&s,0);
    FpFrame pick{100,2,1,257,4,1};
    CHECK(FpSession_Input(&s,&pick,1,false)==FP_IGNORE);
    FpSession_Enable(&s,2);
    CHECK(FpSession_Input(&s,&pick,3,false)==FP_IGNORE && !s.arm_state);
    CHECK(FpSession_Input(&s,&move,301,false)==FP_IGNORE && s.last_ms==2);
    FpSession_Tick(&s,302);
    CHECK(s.error && !s.enabled);
    FpSession_Init(&s,303);
    stop.seq=0;
    CHECK(FpSession_Input(&s,&stop,304,false)==FP_IGNORE);
    FpSession_Enable(&s,305);
    pick.seq=1;
    CHECK(FpSession_Input(&s,&pick,306,false)==FP_ARM);
    CHECK(FpSession_Input(&s,&pick,307,false)==FP_IGNORE && s.last_ms==306);
    std::cout << "PASS FP preparation replay, wrap, peer reset and arm retry\n";
}

// 模拟 gx_mission 交给同机 ROS 的视觉结果，中心在 (320,240)。这些字节不会发给 F407。
B target_image(const gx::Step& step)
{
    B b = {0xAA, uint8_t(step.ring ? 6 : 10), uint8_t(step.ring ? 0x16 : 0x11),
           uint8_t(step.ring ? step.ring : step.color), 1, 64, 0, 240};
    if (!step.ring) b.resize(12);
    uint8_t sum = 0;
    for (size_t i = 2; i < b.size(); ++i) sum += b[i];
    b.push_back(sum);
    return b;
}

// 仿照 field.cpp 同时把两种回报交给 FP1 位姿解析器及 FP5 回执处理。
P feedback(gx::Executor& pi, gx::FP& pose, const FpSession& s, P physical,
           uint16_t seq, bool busy, double time)
{
    P car{};
    int updates = 0;
    FpFrame frames[2]{};
    FpSession_Pose(&frames[0], seq, uint16_t(physical.x), uint16_t(physical.y), uint16_t(physical.q), true);
    FpSession_Status(&s, &frames[1], seq, busy);
    for (const auto& frame : frames) {
        uint8_t bytes[FP_WIRE_SIZE];
        FpWire_Encode(&frame, bytes);
        for (auto byte : bytes) {
            pi.receive(byte, time);
            pose.feed(byte, [&](P p, bool ok) {
                CHECK(ok);
                car = p;
                ++updates;
            });
        }
    }
    CHECK(updates == 1 && gx::dist(car, physical) == 0 && car.q == physical.q);
    CHECK(pi.feedback == time && pi.flags == (busy ? 11 : 3));
    CHECK(pi.arm_id == s.action.a && pi.arm_state == s.arm_state);
    return car;
}

void round_trip()
{
    gx::Executor pi;
    gx::FP pose;
    FpSession board{};
    FpSession_Init(&board, 0);
    FpSession_Enable(&board, 0);
    pi.seq = 65530; // 运行期间指令序号跨过 65535
    pi.job = gx::Mission(320, 240);
    pi.stations = {{"raw",{600,600,0}}, {"process",{1750,600,9000}},
                   {"storage",{1750,1700,18000}}, {"finish",{600,1700,27000}}};
    const std::vector<P> obs = {{1100,600}, {1750,1100}};
    CHECK(gx::plan({2250,150}, pi.stations.at("raw"), obs, clearance).empty());
    P physical{400,450,0};
    CHECK(pi.job.start("156+123+516+231", 0));
    int moves = 0, duplicates = 0, actions = 0, retracts = 0;
    bool busy = false;
    unsigned arm_ticks = 0;
    std::string stack;
    for (unsigned i = 1; i <= 500 && pi.job.current(); ++i) {
        const uint32_t now = 100U * i;
        const double time = now / 1000.;
        const gx::Step step = *pi.job.current();
        const auto car = feedback(pi, pose, board, physical, uint16_t(65530U + i), busy, time);
        const auto path = gx::plan(car, pi.stations.at(step.station), obs, clearance);
        CHECK(path.size() >= 2);
        if (step.slot && !pi.issued) pi.job.observe(target_image(step), now);
        if (i == 1) {
            auto missing = pi;
            const auto denied = decode(missing.update(time + .19, true, car, path));
            CHECK(missing.locked && !denied.flags);
        }
        const auto command = decode(pi.update(time, true, car, path));
        CHECK(!pi.locked);
        if (i == 2) continue; // 单帧掉包，下一周期可以恢复
        const auto event = FpSession_Input(&board, &command, now, busy);
        CHECK(!board.error);
        CHECK(FpSession_Input(&board, &command, now, busy) == FP_IGNORE);
        if (event == FP_DRIVE) {
            CHECK(step.action == "arrive" && command.type == 3 && command.flags == 1);
            physical = {double(command.a), double(command.b), int(command.c)};
            busy = true;
            ++moves;
        } else if (event == FP_STOP) {
            CHECK(command.type == 3 && !command.flags);
            busy = false;
        } else {
            CHECK(!busy && command.type == 4 && command.a == pi.job.sequence());
            if (event == FP_ARM) {
                CHECK(!arm_ticks && board.arm_state == 1);
                ++actions;
                if (step.action == "retract") ++retracts;
                if (step.action == "stack") stack += char('0' + (command.b >> 8));
                arm_ticks = 2;
            } else {
                // 同步号不同传输序号只能续时，不得二次执行。
                CHECK(event == FP_IGNORE && arm_ticks);
                ++duplicates;
                if (!--arm_ticks) FpSession_ArmDone(&board, true);
            }
        }
    }
    CHECK(pi.job.state() == "done" && pi.job.sequence() == 38);
    CHECK(actions == 30 && retracts == 6 && duplicates == 60 && moves > 7);
    CHECK(board.picked == 12 && board.placed == 12 && stack == "213");
    CHECK(gx::dist(physical, pi.stations.at("finish")) == 0 && !busy);
    std::cout << "PASS real backup gx::Executor + F407 FP1/3/4/5, synthetic motion and vision: "
              << "37 steps, " << moves << " waypoints, " << actions << " actions, "
              << duplicates << " retries ignored, 12+12, stack=" << stack << '\n';
}
}

int main()
{
    try {
        check_wire();
        check_sequence_window();
        round_trip();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
