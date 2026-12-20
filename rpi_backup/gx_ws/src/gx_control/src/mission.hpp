/**
 * @file mission.hpp
 * @brief 两轮搬运任务编排。时间统一使用单调时钟毫秒值。
 */
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

namespace gx {
using Bytes = std::vector<uint8_t>;

/// @brief 校验 Vision v3.2 单个完整帧，LEN 包含命令字。
inline bool valid(const Bytes& b) {
    if (b.size() < 4 || b[0] != 0xaa || !b[1] || b[1] > 63 ||
        b.size() != size_t(b[1]) + 3) return false;
    uint8_t sum = 0;
    for (size_t i = 2; i + 1 < b.size(); ++i) sum += b[i];
    return sum == b.back();
}

inline std::string task_code(const Bytes& b) {
    if (!valid(b) || b[2] != 0x10 || b[1] != 13) return {};
    std::string out;
    for (int i = 0; i < 12; ++i) {
        if (i && i % 3 == 0) out += '+';
        if (b[i+3] < 1 || b[i+3] > 6) return {};
        out += char('0' + b[i+3]);
    }
    return out;
}

struct Step {
    std::string action, station;
    int lap, slot = 0, color = 0, ring = 0;
};

/// @brief 槽号随取料顺序固定。第二层按底层颜色寻环。
inline std::vector<Step> plan(const std::string& code) {
    if (code.size() != 15) return {};
    int g[4][3]{};
    std::set<int> ids[4];
    for (int i = 0; i < 4; ++i) {
        if (i && code[4*i-1] != '+') return {};
        for (int j = 0; j < 3; ++j) {
            int value = code[4*i+j] - '0';
            if (value < 1 || value > (i%2 ? 3 : 6) ||
                !ids[i].insert(value).second) return {};
            g[i][j] = value;
        }
    }
    if (ids[0] != ids[2]) return {};
    int base[7]{};
    for (int j = 0; j < 3; ++j) base[g[0][j]] = g[1][j];

    std::vector<Step> out;
    for (int lap = 1; lap <= 2; ++lap) {
        const auto* colors = g[2*lap-2];
        const auto* rings = g[2*lap-1];
        auto visit = [&](const std::string& station) {
            out.push_back({"arrive", station, lap});
        };
        visit("raw");
        for (int j = 0; j < 3; ++j)
            out.push_back({"pick", "raw", lap, j+1, colors[j]});
        out.push_back({"retract", "raw", lap});
        visit("process");
        for (auto op : {"place", "retrieve"})
            for (int j = 0; j < 3; ++j)
                out.push_back({op, "process", lap, j+1, colors[j], rings[j]});
        out.push_back({"retract", "process", lap});
        visit("storage");
        for (int j = 0; j < 3; ++j)
            out.push_back({lap == 1 ? "store" : "stack", "storage", lap,
                           j+1, colors[j], base[colors[j]]});
        out.push_back({"retract", "storage", lap});
    }
    out.push_back({"arrive", "finish", 2});
    return out;
}

/// @brief 仅输出建议。每步需独立完成回执，故障后禁止自动重试。
class Mission {
public:
    explicit Mission(int x = -1, int y = -1, int tolerance = 10)
        : cx(x), cy(y), tol(tolerance) {}

    bool start(const std::string& code, int64_t now) {
        if (!steps.empty()) return false;
        steps = plan(code);
        since = now;
        return !steps.empty();
    }
    const Step* current() const {
        return !fault && index < steps.size() ? &steps[index] : nullptr;
    }
    size_t sequence() const { return index + 1; }
    void tick(int64_t now) {
        if (current() && now-since >= 30000) fault = true;
        if (now-last > 300) hits = 0;
    }
    void begin_action() { if (ready()) active=true; }
    bool ready() const {
        auto s = current();
        return s && (active || !s->slot || hits >= 3);
    }
    std::string state() const {
        if (fault) return "fault";
        if (steps.empty()) return "idle";
        if (!current()) return "done";
        return ready() ? "wait_result" : "align";
    }

    /// @brief 识别结果须连续命中三次，偏离目标时重新计数。
    void observe(const Bytes& b, int64_t now) {
        tick(now);
        auto s = current();
        if (!s || !s->slot || cx < 0 || cy < 0 || tol < 0) return;
        if (!valid(b)) { hits = 0; return; }
        if (b[2] == 0x15) return;
        bool match = s->ring ? (b[2] == 0x16 && b[1] == 6 && b[3] == s->ring)
                             : (b[2] == 0x11 && b[1] == 10 && b[3] == s->color);
        if (!match || std::abs(256*b[4]+b[5]-cx) > tol ||
                      std::abs(256*b[6]+b[7]-cy) > tol) {
            hits = 0;
            return;
        }
        if (hits && now-last < 20) return;
        last = now;
        hits = std::min(hits+1, 3);
    }
    bool complete(size_t seq, bool success, int64_t now) {
        tick(now);
        if (!current() || sequence() != seq) return false;
        if (!success) { fault = true; return false; }
        if (!ready()) return false;
        active=false;
        ++index;
        hits = 0;
        since = now;
        return true;
    }
private:
    std::vector<Step> steps;
    size_t index = 0;
    int64_t since = 0, last = 0;
    int cx, cy, tol, hits = 0;
    bool fault = false, active = false;
};
}  // namespace gx
