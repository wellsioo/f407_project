
/**
 * @file
 * @brief 雷达分帧、F407 定位链路及场地路径规划。内部距离统一为毫米。
 */
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <queue>
#include <vector>
#include <string>

namespace gx {
using B = std::vector<uint8_t>;

/**
 * @brief 读取小端无符号 16 位数。
 *
 * @param[in]  b  输入字节序列
 * @param[in]  i  首字节索引
 *
 * @return 解码值
 */
inline unsigned u(const B &b, int i) {
    return b.at(i) + 256u * b.at(i + 1);
}

/**
 * @brief 按补码读取小端有符号 16 位数。
 *
 * @param[in]  b  输入序列
 * @param[in]  i  首字节索引
 *
 * @return 有符号整数
 */
inline int si(const B &b, int i) {
    return int16_t(u(b, i));
}

/**
 * @brief 从载荷起始处读取小端 32 位扫描编号。
 *
 * @param[in]  b  至少四字节的载荷
 *
 * @return 扫描编号
 */
inline uint32_t seq(const B &b) {
    return u(b, 0) | (u(b, 2) << 16);
}

/**
 * @brief 追加低 16 位，低字节在前。
 *
 * @param[in,out]  b  目标缓冲区
 * @param[in]      v  待编码值
 */
inline void put(B &b, unsigned v) {
    b.push_back(v & 255);
    b.push_back(v >> 8);
}

/**
 * @brief 计算 CRC-16，初值 0xFFFF，多项式 0x1021。
 *
 * @param[in]  b  输入字节
 * @param[in]  n  参与计算的前缀长度，不得超过 b.size()
 *
 * @return 校验值
 */
inline uint16_t crc(const B &b, size_t n) {
    uint16_t c = 65535;
    for (size_t i = 0; i < n; i++) {
        c ^= unsigned(b[i]) << 8;
        for (int j = 0; j < 8; j++)
            c = (c << 1) ^ ((c & 32768) ? 0x1021 : 0);
    }
    return c;
}

/**
 * @brief 构造雷达命令并编码零字节。
 *
 * @param[in]  op  操作码
 * @param[in]  n   命令序号
 * @param[in]  p   命令载荷
 *
 * @return 含 CRC 和末尾零分隔符的帧
 */
inline B wire(int op, unsigned n, B p = {}) {
    B b = {76, 82, 6, 1, uint8_t(op)};
    put(b, n);
    put(b, p.size());
    b.insert(b.end(), p.begin(), p.end());
    put(b, crc(b, b.size()));
    B a{1};
    size_t k = 0;
    for (auto v : b) {
        if (!v) {
            k = a.size();
            a.push_back(1);
        } else {
            a[k]++;
            a.push_back(v);
        }
    }
    a.push_back(0);
    return a;
}

/// @brief 雷达流解码器。超长帧丢弃至下一个零分隔符。
struct Decoder {
    B buf;
    unsigned bad = 0;
    bool discard = false;

    /**
 * @brief 逐字节恢复雷达帧，校验版本、长度与 CRC。
 *
 * @tparam     F   可调用对象类型
 * @param[in]  x   串口字节
 * @param[in]  fn  完整帧回调，接收操作码与载荷
 */
    template <class F> void feed(uint8_t x, F fn) {
        if (x) {
            if (buf.size() >= 236)
                discard = true;
            else
                buf.push_back(x);
            return;
        }
        B a;
        a.swap(buf);
        if (discard) {
            bad++;
            discard = false;
            return;
        }
        B b;
        for (size_t i = 0; i < a.size();) {
            size_t e = i + a[i];
            if (e > a.size()) {
                bad++;
                return;
            }
            b.insert(b.end(), a.begin() + i + 1, a.begin() + e);
            i = e;
            if (i < a.size())
                b.push_back(0);
        }
        if (b.size() < 11 || u(b, 0) != 0x524c || b[2] != 6 || b[3] != 1 ||
            u(b, 7) + 11 != b.size() || u(b, b.size() - 2) != crc(b, b.size() - 2)) {
            bad++;
            return;
        }
        fn(b[4], B(b.begin() + 9, b.end() - 2));
    }
};

/**
 * @brief 平面坐标 x、y 以毫米表示。
 *
 * 点云用 q 保存质量值，位姿用 q 保存航向角（0.01°）。
 */
struct P {
    double x = 0, y = 0;
    int q = 0;
};

/// @brief 按扫描编号和分片偏移重组点云。质量值为负表示该点尚未收到。
struct Cloud {
    uint32_t id = 0;
    bool open = false;
    double hz = 0;
    std::vector<P> p;

    /**
 * @brief 处理起始帧、点分片或结束帧，拒绝冲突的重复点。
 *
 * @param[in]  t  帧类型 132、133 或 134
 * @param[in]  b  已解码载荷
 *
 * @return 仅当结束帧有效且点集完整时返回 true
 */
    bool add(int t, const B &b) {
        if (t == 132 && b.size() == 14) {
            id = seq(b);
            hz = u(b, 8) * 0.1;
            p.assign(u(b, 10), P{0, 0, -1});
            open = true;
            return false;
        }
        if (!open || b.size() < 7 || id != seq(b)) {
            open = false;
            return false;
        }

        // 按分片偏移写入，允许内容相同的重传。
        if (t == 133) {
            unsigned off = u(b, 4);
            if (off + b[6] > p.size() || b.size() != 7u + 5u * b[6]) {
                open = false;
                return false;
            }
            for (unsigned i = 0; i < b[6]; ++i) {
                auto &v = p[off + i];
                int j = 7 + 5 * i;
                P r{double(si(b, j)), double(si(b, j + 2)), b[j + 4]};
                if (v.q != -1 && (v.x != r.x || v.y != r.y || v.q != r.q)) {
                    open = false;
                    return false;
                }
                v = r;
            }
            return false;
        }
        open = false;
        return t == 134 && b.size() == 9 && u(b, 4) == p.size() && !b[6] &&
               std::all_of(p.begin(), p.end(), [](P v) {
                   return v.q >= 0;
               });
    }
};

/// @brief F407 位姿接收器。按 14 字节滑窗重同步，跳过相邻重复序号。
struct FP {
    B buf;
    int last = -1;

    /**
 * @brief 接收定位帧并检查坐标及航向范围。
 *
 * @tparam     F   可调用对象类型
 * @param[in]  v   输入字节
 * @param[in]  fn  接收位姿及有效标志的回调
 */
    template <class F> void feed(uint8_t v, F fn) {
        buf.push_back(v);
        if (buf.size() < 14)
            return;
        if (buf[0] != 'F' || buf[1] != 'P' || buf[2] != 1 || u(buf, 12) != crc(buf, 12)) {
            buf.erase(buf.begin());
            return;
        }
        if (int(u(buf, 3)) != last) {
            last = u(buf, 3);
            fn(P{double(si(buf, 5)), double(si(buf, 7)), int(u(buf, 9))},
               buf[11] == 1 && u(buf, 5) <= 2400 && u(buf, 7) <= 2400 && u(buf, 9) < 36000);
        }
        buf.clear();
    }
};

/**
 * @brief 编码发往 F407 的下一航点建议。
 *
 * @param[in]  n   序号
 * @param[in]  p   场地航点，mm
 * @param[in]  ok  为假时清零坐标并标记无效
 *
 * @return 14 字节 FP 帧
 */
inline B reply(unsigned n, P p, bool ok) {
    B b = {'F', 'P', 2};
    put(b, n);
    put(b, ok ? std::lround(p.x) : 0);
    put(b, ok ? std::lround(p.y) : 0);
    put(b, 0);
    b.push_back(ok);
    put(b, crc(b, b.size()));
    return b;
}

/**
 * @brief 绕原点旋转，保留质量或航向字段。
 *
 * @param[in]  p  输入点
 * @param[in]  a  旋转角，rad
 *
 * @return 旋转结果
 */
inline P rotate(P p, double a) {
    return {p.x * cos(a) - p.y * sin(a), p.x * sin(a) + p.y * cos(a), p.q};
}

/**
 * @brief 计算平面欧氏距离。
 *
 * @param[in]  a  起点
 * @param[in]  b  终点
 *
 * @return 距离，mm
 */
inline double dist(P a, P b) {
    return hypot(a.x - b.x, a.y - b.y);
}

/**
 * @brief 在 2.4 m 方形场地内搜索可通行路径。
 *
 * 网格间距为 100 mm，每个节点检查八个方向。能直达目标时结束搜索。
 *
 * @param[in]  start  当前位置，mm
 * @param[in]  goal   目标位置，mm
 * @param[in]  obs    场地坐标系障碍点，mm
 * @param[in]  r      对边界和障碍物预留的半径，mm
 *
 * @return 含起终点的折线，端点无效或无路可达时为空
 */
inline std::vector<P> plan(P start, P goal, const std::vector<P> &obs, double r) {
    auto inside = [&](P a) {
        return a.x >= r && a.y >= r && a.x <= 2400 - r && a.y <= 2400 - r;
    };
    auto free = [&](P a, P b) {
        if (!inside(a) || !inside(b))
            return false;
        double dx = b.x - a.x, dy = b.y - a.y, d = dx * dx + dy * dy;
        for (auto o : obs) {

            // 投影限制在线段内，同时覆盖起点和终点附近的障碍物。
            double f = d ? std::clamp(((o.x - a.x) * dx + (o.y - a.y) * dy) / d, 0., 1.) : 0;
            double x = o.x - a.x - dx * f, y = o.y - a.y - dy * f;
            if (x * x + y * y <= r * r)
                return false;
        }
        return true;
    };
    if (!free(start, start) || !free(goal, goal))
        return {};
    using Q = std::pair<double, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> queue;
    std::array<double, 626> g;
    g.fill(1e10);
    std::array<int, 626> prev{};

    // 网格占用编号 0 至 624。额外的 625 保留车辆的真实起点。
    auto pos = [&](int i) {
        return i == 625 ? start : P{100. * (i / 25), 100. * (i % 25)};
    };
    g[625] = 0;
    prev[625] = -1;
    queue.push({dist(start, goal), 625});
    while (!queue.empty()) {
        auto [cost, i] = queue.top();
        queue.pop();
        P a = pos(i);
        if (cost > g[i] + dist(a, goal) + 1e-6)
            continue;

        // 检查到目标的整条线段，通过后沿前驱回溯。
        if (free(a, goal)) {
            std::vector<P> line{goal};
            for (int j = i; j >= 0; j = prev[j])
                line.push_back(pos(j));
            std::reverse(line.begin(), line.end());
            return line;
        }
        for (int x = -1; x <= 1; x++)
            for (int y = -1; y <= 1; y++) {
                int h = int(round(a.x / 100)) + x, k = int(round(a.y / 100)) + y;
                if (h < 0 || k < 0 || h > 24 || k > 24)
                    continue;
                int j = h * 25 + k;
                P b = pos(j);
                double c = g[i] + dist(a, b);
                if (c < g[j] && free(a, b)) {
                    prev[j] = i;
                    g[j] = c;
                    queue.push({c + dist(b, goal), j});
                }
            }
    }
    return {};
}
} // namespace gx
