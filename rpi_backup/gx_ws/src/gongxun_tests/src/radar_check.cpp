
/**
 * @file
 * @brief 独立的 ROS 2 点云实测、录制数据回放与回环验证。
 */
#include "core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav_msgs/msg/path.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>

using namespace gx;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Msg = sensor_msgs::msg::PointCloud2;
using Text = std_msgs::msg::String;
using Path = nav_msgs::msg::Path;

/**
 * @brief 从录制载荷重建协议帧并组装扫描轮次。
 *
 * @param[in]  file  回放文件路径
 *
 * @return 按录制顺序排列的完整点云
 */
std::vector<std::vector<P>> read_fixture(const std::string &file) {
    std::ifstream in(file);
    std::string line;
    Decoder d;
    Cloud cloud;
    std::vector<std::vector<P>> frames;
    while (in >> line) {
        if (line.size() % 2)
            throw std::runtime_error("odd hex input");
        for (size_t i = 0; i < line.size(); i += 2) {
            d.feed(std::stoul(line.substr(i, 2), nullptr, 16), [&](int type, const B &body) {
                if (type >= 132 && type <= 134 && cloud.add(type, body))
                    frames.push_back(cloud.p);
            });
        }
    }
    if (d.bad || frames.size() != 42)
        throw std::runtime_error("replay fixture incomplete");
    return frames;
}

/**
 * @brief 将毫米点集转换为米制 ROS 点云。
 *
 * @param[in]  frame  单轮数据
 * @param[in]  stamp  ROS 时间戳
 *
 * @return radar_reference 坐标系中的 PointCloud2
 */
Msg message(const std::vector<P> &frame, const rclcpp::Time &stamp) {
    Msg m;
    m.header.stamp = stamp;
    m.header.frame_id = "radar_reference";
    sensor_msgs::PointCloud2Modifier mod(m);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(frame.size());
    sensor_msgs::PointCloud2Iterator<float> x(m, "x"), y(m, "y"), z(m, "z");
    for (const auto &p : frame) {
        *x = p.x / 1000.;
        *y = -p.y / 1000.;
        *z = 0;
        ++x;
        ++y;
        ++z;
    }
    return m;
}

/**
 * @brief 执行实测、回放或回环自检。实测统计路径消息到达次数，空路径也计数。
 *
 * @param[in]  argc  参数个数
 * @param[in]  argv  模式和可选回放路径
 *
 * @return 0 通过，1 检查失败，2 模式非法
 */
int run(int argc, char **argv) {
    std::string mode = argc > 1 ? argv[1] : "--live";
    bool self = mode == "--self-test", replay = self || mode == "--replay";
    if (!replay && mode != "--live") {
        std::cerr << "--live | --replay | --self-test FILE\n";
        return 2;
    }
    auto node = rclcpp::Node::make_shared(replay ? "gx_replay" : "gx_live_check");
    auto topic = replay ? "/gx_test/points" : "/radar/points";
    auto report =
        node->create_publisher<Text>("/gx_test/report", rclcpp::QoS(1).transient_local());
    std::vector<std::vector<P>> frames;
    rclcpp::Publisher<Msg>::SharedPtr pub;
    if (replay) {
        frames = read_fixture(
            self && argc > 2 ? argv[2]
                             : ament_index_cpp::get_package_share_directory("gongxun_tests") +
                                   "/replay.txt");
        pub = node->create_publisher<Msg>(topic, rclcpp::QoS(64).reliable());
    }
    size_t got = 0, total = 0, wrong = 0, states = 0, paths = 0, sent = 0;
    auto start = Clock::now(), first = start, last = start, next = start;
    double max_gap = 0;
    int64_t stamp = -1;
    auto sub = node->create_subscription<Msg>(
        topic, replay ? rclcpp::QoS(64).reliable() : rclcpp::QoS(10).best_effort(),
        [&](Msg::ConstSharedPtr m) {
            auto t = Clock::now();
            if (!got)
                first = t;
            else
                max_gap = std::max(max_gap, std::chrono::duration<double>(t - last).count());
            last = t;
            int64_t st = rclcpp::Time(m->header.stamp).nanoseconds();
            if (st <= stamp || m->height != 1 || !m->width || m->point_step < 12 ||
                m->data.size() != size_t(m->point_step) * m->width ||
                (m->header.frame_id != "radar_reference" && m->header.frame_id != "map")) {
                wrong++;
                return;
            }
            stamp = st;
            if (replay && (got >= frames.size() || frames[got].size() != m->width)) {
                wrong++;
                return;
            }
            sensor_msgs::PointCloud2ConstIterator<float> x(*m, "x"), y(*m, "y"), z(*m, "z");
            for (unsigned i = 0; i < m->width; i++, ++x, ++y, ++z) {
                if (!std::isfinite(*x) || !std::isfinite(*y) || *z != 0)
                    wrong++;
                if (replay && (std::abs(*x * 1000 - frames[got][i].x) > .01 ||
                               std::abs(*y * 1000 + frames[got][i].y) > .01))
                    wrong++;
            }
            got++;
            total += m->width;
        });
    rclcpp::Subscription<Text>::SharedPtr state;
    rclcpp::Subscription<Path>::SharedPtr path;
    if (!replay) {
        state = node->create_subscription<Text>("/field/state", 5, [&](Text::ConstSharedPtr s) {
            if (!s->data.empty())
                states++;
        });
        path = node->create_subscription<Path>("/plan", 5, [&](Path::ConstSharedPtr p) {
            if (p->header.frame_id == "map")
                paths++;
        });
    }
    std::cout << "Listening on " << topic << std::endl;
    while (rclcpp::ok() && Clock::now() - start < (replay ? 17s : 12s)) {
        rclcpp::spin_some(node);
        if (replay && sent < frames.size() && pub->get_subscription_count() &&
            Clock::now() >= next) {
            pub->publish(message(frames[sent++], node->now()));
            next = Clock::now() + (self ? 5ms : 166ms);
        }
        if ((replay && got == 42) || (!replay && got >= 30 && states && paths))
            break;
        std::this_thread::sleep_for(3ms);
    }
    double secs = std::chrono::duration<double>(last - first).count();
    bool ok = !wrong && (replay ? got == 42 && total == 1822
                                : got >= 30 && states && paths && max_gap < .55);
    Text result;
    result.data = std::string(ok ? "PASS " : "FAIL ") + topic +
                  " frames=" + std::to_string(got) + " points=" + std::to_string(total) +
                  " invalid=" + std::to_string(wrong) + " state=" + std::to_string(states) +
                  " path_messages=" + std::to_string(paths) +
                  " hz=" + std::to_string(secs > 0 ? (got - 1) / secs : 0) +
                  " max_gap_s=" + std::to_string(max_gap);
    std::cout << result.data << std::endl;
    report->publish(result);
    std::this_thread::sleep_for(250ms);
    return ok ? 0 : 1;
}

/**
 * @brief 管理 ROS 上下文和测试异常。
 *
 * @param[in]  argc  参数数量
 * @param[in]  argv  命令行参数
 *
 * @return 测试退出码，异常时为 2
 */
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int code = 2;
    try {
        code = run(argc, argv);
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
    }
    rclcpp::shutdown();
    return code;
}
