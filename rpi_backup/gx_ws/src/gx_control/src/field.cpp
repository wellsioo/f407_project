
/**
 * @file
 * @brief ROS 2 赛场节点，协调雷达扫描、定位、路径发布和网页调试。
 */
#include "io.hpp"
#include "executor.hpp"
#include "radar_pose.hpp"
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>
#include <fstream>
#include <sstream>
#include <regex>
#include <optional>
#include <iomanip>

using namespace gx;
using namespace std::chrono_literals;
using CloudMsg = sensor_msgs::msg::PointCloud2;
using Pose = geometry_msgs::msg::PoseStamped;
using Path = nav_msgs::msg::Path;
using Text = std_msgs::msg::String;
constexpr double rad = 3.141592653589793 / 180.;

/**
 * @brief 使用标准库为字符串添加引号并转义引号和反斜杠。
 *
 * @param[in]  s  原字符串
 *
 * @return 带引号的字符串
 */
std::string quote(std::string s) {
    std::ostringstream o;
    o << std::quoted(s);
    return o.str();
}

/// @brief 管理雷达与主控串口，发布点云、场地状态和路径。
struct Field : rclcpp::Node {

    // 硬件链路与网页服务
    using Vision = std_msgs::msg::UInt8MultiArray;
    Executor exec;
    bool execute=false, drive_check=false;
    rclcpp::Publisher<Text>::SharedPtr report;
    rclcpp::Subscription<Vision>::SharedPtr vision;
    rclcpp::Subscription<Text>::SharedPtr halt;
    Http web;
    Serial lidar, mcu;
    Decoder decoder;
    Cloud cloud;
    FP fp;

    // 设备配置与扫描会话
    std::string port, adapter, html, status = "等待连接", firmware, link = "未连接";
    int zone, rounds = 0, loss = 0, pending = 0;
    unsigned txid = 0, fpseq = 0;
    double angle, dx, dy, radius, started = 0, beat = 0, hello = 0, wait = 0, latest = 0,
                                  poseTime = 0, lastAdvice = 0, lastConnect = -10,
                                  startedScan = 0, rate = 0, finish = 0;
    bool calibrated, advisory, once = false, ack = false, evt = false, located = false,
                               mapped = false;

    // 场地坐标与规划结果（mm）
    P origin, car, scanner;
    std::optional<P> goal;
    std::vector<P> points, line;
    std::string targets = "[]";
    std::map<uint32_t, B> grids, results;

    // ROS 2 发布、订阅与定时器
    rclcpp::Publisher<CloudMsg>::SharedPtr pc;
    rclcpp::Publisher<Pose>::SharedPtr posePub;
    rclcpp::Publisher<Path>::SharedPtr pathPub;
    rclcpp::Publisher<Text>::SharedPtr statePub;
    rclcpp::Subscription<Pose>::SharedPtr goalSub;
    rclcpp::TimerBase::SharedPtr ioTimer, navTimer;

    /// @brief 加载参数与网页资源，创建 ROS 话题及定时任务。
    Field() : Node("gx_control") {
        port = declare_parameter<std::string>("radar", "/dev/not-configured-radar");
        adapter = declare_parameter<std::string>("mcu", "disabled");
        zone = declare_parameter<int>("zone", 1);
        calibrated = declare_parameter<bool>("calibrated", false);
        advisory = declare_parameter<bool>("advisory", false);
        angle = declare_parameter<double>("ref_deg", 0.) * rad;
        dx = declare_parameter<double>("dx_mm", 0.);
        dy = declare_parameter<double>("dy_mm", 0.);
        // 仅对测量时的固定挡位使用标定坐标。
        const double extension = declare_parameter<double>("radar_extension_mm", -1.);
        const double measured = declare_parameter<double>("radar_calibration_mm", -1.);
        if (calibrated && (!gx::radar_pose_matches(extension, measured) ||
                           !std::isfinite(angle) || !std::isfinite(dx) || !std::isfinite(dy)))
            throw std::runtime_error("Check fixed radar position and calibrated extrinsics");
        // 2027 总装。沿 +X 外伸 72 mm 时，雷达包围盒远角距轮组中心约 251.35 mm。
        constexpr double radar_bound = 252.;
        radius = declare_parameter<double>("clearance_mm", 260.);
        if (!std::isfinite(radius) || radius < radar_bound)
            throw std::runtime_error("2027 radar envelope requires clearance_mm >= 252");
        if ((zone != 1 && zone != 2) || radius > 600 || port == adapter ||
            port.find("/dev/") != 0)
            throw std::runtime_error("invalid parameters");
        std::ifstream f(ament_index_cpp::get_package_share_directory("gx_control") +
                        "/web/index.html");
        if (!f)
            throw std::runtime_error("missing web/index.html");
        std::ostringstream ss;
        ss << f.rdbuf();
        html = ss.str();

        // 点云使用传感器 QoS，状态和规划结果独立发布。
        pc = create_publisher<CloudMsg>("radar/points", rclcpp::SensorDataQoS());
        posePub = create_publisher<Pose>("chassis/pose", 5);
        pathPub = create_publisher<Path>("plan", 1);
        statePub = create_publisher<Text>("field/state", 1);

        execute=declare_parameter<bool>("execute",false);
        drive_check=declare_parameter<bool>("drive_check",false);
        if (drive_check && (execute || advisory || !calibrated || adapter=="disabled"))
            throw std::runtime_error("drive_check requires calibration, MCU and exclusive mode");
        if (execute) {
            if (!calibrated || advisory || adapter=="disabled" ||
                !std::isfinite(radius+dx+dy+angle))
                throw std::runtime_error("control requires calibrated radar and dedicated MCU");
            int cx=declare_parameter<int>("cx",-1), cy=declare_parameter<int>("cy",-1);
            if (cx<0 || cy<0) throw std::runtime_error("missing camera calibration");
            exec.job=Mission(cx,cy);
            for (std::string name : {"raw","process","storage","finish"}) {
                auto v=declare_parameter<std::vector<int64_t>>(name,std::vector<int64_t>{-1,-1,-1});
                if (v.size()!=3 || v[0]<radius || v[1]<radius || v[0]>2400-radius ||
                    v[1]>2400-radius || v[2]<0 || v[2]>=36000)
                    throw std::runtime_error("invalid station "+name);
                exec.stations[name]=P{double(v[0]),double(v[1]),int(v[2])};
            }
            report=create_publisher<Text>("mission/status",1);
            halt=create_subscription<Text>("mission/stop",1,[this](Text::ConstSharedPtr) {
                exec.abort();
            });
            vision=create_subscription<Vision>("mission/vision",1,[this](Vision::ConstSharedPtr m) {
                if (exec.locked || !fresh() || once || !mapped || !valid()) return;
                auto ms=int64_t(tick()*1000);
                if (exec.job.state()=="idle") {
                    if ((exec.flags&31)==3 && tick()-exec.feedback<.18 && !exec.arm_id)
                        exec.job.start(task_code(m->data),ms);
                }
                else if (!exec.issued) exec.job.observe(m->data,ms);
            });
        }
        // ROS map 使用米，场地使用毫米，两个坐标系的 Y 轴方向相反。
        goalSub = create_subscription<Pose>("goal_pose", 1, [this](Pose::ConstSharedPtr p) {
            if (execute || drive_check) return;
            auto v = p->pose.position;
            if (p->header.frame_id == "map" && v.x >= 0 && v.x <= 2.4 && v.y <= 0 &&
                v.y >= -2.4) {
                goal = P{1000 * v.x, -1000 * v.y};
                line.clear();
            }
        });

        // 串口轮询与路径更新使用不同周期。
        ioTimer = create_wall_timer(5ms, [this] {
            poll();
        });
        navTimer = create_wall_timer(100ms, [this] {
            navigate();
        });
        RCLCPP_INFO(get_logger(), "Field ready: 127.0.0.1:8788, radar %s", port.c_str());
    }

    /// @brief 退出时结束雷达会话。
    ~Field() {
        stop("已停止");
    }

    /**
 * @brief 检查定位标志和位姿时效。
 *
 * @return 定位有效且距更新不足 300 ms 时为真
 */
    bool valid() const {
        return located && tick() - poseTime < .30;
    }

    /**
 * @brief 检查雷达连接和完整扫描时间。
 *
 * @return 串口打开且最近完整帧距今不足 550 ms 时为真
 */
    bool fresh() const {
        return lidar.fd >= 0 && latest > 0 && tick() - latest < .55;
    }

    /**
 * @brief 编码并发送雷达命令，递增发送序号。
 *
 * @param[in]  op  操作码
 * @param[in]  p   命令载荷
 */
    void tx(int op, B p = {}) {
        lidar.send(wire(op, txid++, p));
    }

    /**
 * @brief 结束当前雷达会话并更新状态。
 *
 * @param[in]  msg  页面状态信息
 */
    void stop(std::string msg) {
        if (lidar.fd >= 0) {
            try {
                tx(4);
                tx(25, {0});
            } catch (...) {
            }
            lidar.reset();
        }
        pending = 0;
        line.clear();
        status = msg;
        finish = 0;
    }

    /**
 * @brief 发起命令并跟踪应答状态。
 *
 * @param[in]  op  操作码
 * @param[in]  p   参数字节
 */
    void ask(int op, B p = {}) {
        wait = tick();
        pending = op;
        ack = evt = false;
        tx(op, p);
    }

    /**
 * @brief 重置扫描会话并开始握手。
 *
 * @param[in]  single  为真时只扫描一次
 * @param[in]  z       工作区编号
 */
    void begin(bool single, int z) {
        stop("已停止");
        decoder = {};
        cloud = {};
        rounds = loss = 0;
        latest = 0;
        points.clear();
        targets = "[]";
        mapped = false;
        rate = 0;
        results.clear();
        grids.clear();
        firmware.clear();
        zone = z;
        once = single;
        lidar.start(port);
        started = beat = hello = tick();
        status = "握手中";
        ask(1);
    }

    /**
 * @brief 将场地坐标转为 ROS map 位姿，Y 轴与航向取反。
 *
 * @param[in]  v  位置为 mm，航向为百分之一度
 *
 * @return 以米和四元数表示的带时间戳位姿
 */
    Pose pose(P v) {
        Pose p;
        p.header.frame_id = "map";
        p.header.stamp = now();
        p.pose.position.x = v.x * .001;
        p.pose.position.y = -v.y * .001;
        p.pose.orientation.z = sin(-v.q * rad / 200);
        p.pose.orientation.w = cos(-v.q * rad / 200);
        return p;
    }

    /**
 * @brief 根据安装偏移和当前位姿投影点云。缺少标定或有效定位时使用 radar_reference 坐标系。
 */
    void publishCloud() {
        points = cloud.p;
        rate = cloud.hz;
        rounds++;
        latest = tick();
        mapped = calibrated && valid();
        scanner = origin;
        if (mapped) {

            // 先把安装偏移旋转到场地坐标系，再平移到车体当前位置。
            auto shift = rotate({dx, dy}, car.q * .01 * rad);
            scanner = {car.x + shift.x, car.y + shift.y};
            for (auto &v : points) {
                auto p = rotate({v.x - origin.x, v.y - origin.y}, car.q * .01 * rad - angle);
                v.x = p.x + scanner.x;
                v.y = p.y + scanner.y;
            }
        }

        // 只有定位和安装标定均有效，才允许使用 map 坐标系。
        CloudMsg m;
        m.header.frame_id = mapped ? "map" : "radar_reference";
        m.header.stamp = now();
        sensor_msgs::PointCloud2Modifier mod(m);
        mod.setPointCloud2FieldsByString(1, "xyz");
        mod.resize(points.size());
        if (!points.empty()) {
            sensor_msgs::PointCloud2Iterator<float> x(m, "x"), y(m, "y"), z(m, "z");
            for (auto v : points) {
                *x = v.x * .001;
                *y = -v.y * .001;
                *z = 0;
                ++x;
                ++y;
                ++z;
            }
        }
        pc->publish(m);
    }

    /**
 * @brief 根据应答和事件推进握手、选区及扫描流程。
 *
 * @param[in]  t  雷达帧类型
 * @param[in]  b  解码载荷
 */
    void event(int t, const B &b) {
        if (t == 140)
            throw std::runtime_error("雷达错误 " + std::to_string(b.at(0)));
        if (t == 129 && b.size() == 13) {
            if (b[2] != 6)
                throw std::runtime_error("协议不匹配");
            firmware = std::to_string(b[0]) + "." + std::to_string(b[1]);
            origin = {double(si(b, 4)), double(si(b, 6))};
            if (pending == 1 || pending == 5)
                evt = b[3] == zone || pending == 1;
            if (pending == 1) {
                activeZone = b[3];
                running = b[10];
            }
            if (!pending && b[3] != zone)
                throw std::runtime_error("区域已改变");
        }
        if (t == 142 && pending == 19)
            evt = true;
        if (t == 130 && b.size() == 2 && b[0] == pending) {
            if (b[1])
                throw std::runtime_error("设备拒绝命令 " + std::to_string(pending));
            ack = true;
        }
        if (ack && pending) {

            // 握手完成后依次确认运行状态、工作区和扫描模式。
            if (pending == 1 && evt)
                ask(running ? 4 : 19);
            else if (pending == 4)
                ask(19);
            else if (pending == 19 && evt) {
                if (activeZone != zone)
                    ask(5, {uint8_t(zone)});
                else
                    ask(25, {1});
            } else if (pending == 5 && evt)
                ask(25, {1});
            else if (pending == 25)
                ask(once ? 7 : 3);
            else if (pending == 7 || pending == 3) {
                pending = 0;
                status = "正在扫描";
                startedScan = tick();
            }
        }
        if (pending)
            return;
        if (t >= 132 && t <= 134) {
            if (t == 132 && cloud.open)
                loss++;
            if (cloud.add(t, b))
                publishCloud();
            else if (t == 134)
                loss++;
        }
        if ((t == 135 || t == 141) && b.size() >= 5) {
            auto id = seq(b);
            if (t == 141 && b.size() == 5u + b[4])
                grids[id] = b;
            if (t == 135 && b.size() >= 8 && b.size() == 8u + b[7] * 8u && !b[6] &&
                (!once || b[4] == 14))
                results[id] = b;
            if (grids.count(id) && results.count(id)) {
                auto &g = grids[id], &r = results[id];
                if (g[4] != r[7])
                    throw std::runtime_error("结果未配对");
                std::ostringstream ss;
                ss << "[";
                for (int i = 0; i < r[7]; i++) {
                    int j = 8 + 8 * i;
                    ss << (i ? ",[" : "[") << si(r, j) << "," << si(r, j + 2) << ","
                       << int(r[j + 4]) << "," << int(r[j + 5]) << "," << u(r, j + 6) << ","
                       << int(g[5 + i]) << "]";
                }
                targets = ss.str() + "]";
                results.clear();
                grids.clear();
                if (once)
                    finish = tick() + .12;
            }
            if (results.size() + grids.size() > 64)
                throw std::runtime_error("结果超时");
        }
    }

    int activeZone = 0, running = 0;

    /// @brief 轮询串口与会话状态，处理扫描超时。
    void poll() {
        if (lidar.fd >= 0)
            try {
                lidar.read_some([this](uint8_t x) {
                    decoder.feed(x, [this](int t, const B &b) {
                        event(t, b);
                    });
                });
                double t = tick();
                if (t - beat > .47) {
                    tx(2);
                    beat = t;
                }
                if (pending && t - wait > 1.55)
                    throw std::runtime_error("命令超时 " + std::to_string(pending));
                if (pending == 1 && t - hello > .2) {
                    tx(1);
                    hello = t;
                }
                if (!pending && t - hello > 1.85) {
                    tx(1);
                    hello = t;
                }
                if (finish && t >= finish)
                    stop(rounds == 14 && !loss ? "14 圈扫描完成" : "结果已收，点云缺圈");
                else if (!pending && (t - std::max(startedScan, latest) > 3 ||
                                      (once && t - startedScan > 9)))
                    stop("扫描超时");
            } catch (const std::exception &e) {
                stop(e.what());
            }
        if (adapter != "disabled")
            try {
                if (mcu.fd < 0 && tick() - lastConnect > 2) {
                    lastConnect = tick();
                    mcu.start(adapter);
                    fp = {};
                }
                if (mcu.fd >= 0)
                    mcu.read_some([this](uint8_t v) {
                        if (execute || drive_check) exec.receive(v,tick());
                        fp.feed(v, [this](P p, bool ok) {
                            car = p;
                            located = ok;
                            poseTime = tick();
                            if (ok)
                                posePub->publish(pose(p));
                        });
                    });
                if (mcu.fd >= 0) {
                    if (fp.last < 0)
                        link = "串口已打开，等待 FP1";
                    else if (tick() - poseTime >= .30)
                        link = "FP1 接收超时";
                    else
                        link = located ? "位姿在线" : "FP1 在线，等待有效位姿";
                }
            } catch (const std::exception &e) {
                link = e.what();
                located = false;
                mcu.reset();
            }
        web.poll([this](const std::string &h, const std::string &body) {
            return handle(h, body);
        });
    }

    std::string why;

    /**
 * @brief 检查定位、标定、扫描时效和目标，再发布路径。启用建议模式时向主控反馈航点有效性。
 */
    void navigate() {
        if (execute) {
            goal.reset();
            if (auto s=exec.job.current()) goal=exec.stations.at(s->station);
        }
        line.clear();
        why = "等待新点云";
        if (fresh() && !points.empty()) {
            if (!valid())
                why = "等待有效车位";
            else if (!calibrated || !mapped)
                why = "等待雷达安装标定";
            else if (!goal)
                why = "点击设置目标";
            else {
                line = plan(car, *goal, points, radius);
                why = line.empty() ? "净空不足" : "路径建议";
            }
        }
        Path m;
        m.header.frame_id = "map";
        m.header.stamp = now();
        for (auto v : line) {
            v.q = 0;
            m.poses.push_back(pose(v));
        }
        pathPub->publish(m);

        // 建议模式仅回传下一航点，路径不可用时清除有效位。
        if(execute) {
            const double t=tick();
            auto b=exec.update(t, fresh() && valid() && mapped && !once &&
                                t-latest<.35 && t-poseTime<.15 && mcu.fd>=0,car,line);
            if(mcu.fd>=0) {
                try { mcu.send(b); }
                catch (...) { exec.abort(); located=false; mcu.reset(); }
            }
            Text msg;
            msg.data=exec.status();
            report->publish(msg);
        }
        if (drive_check) {
            auto b=exec.packet();
            if (goal) {
                if (!drive_check_available() || line.size()<2) {
                    goal.reset();
                    why="底盘测试已停车，定位、雷达、路径或主控许可失效";
                } else if (dist(car,*goal)<=12) {
                    goal.reset();
                    why="已到目标附近，正在停车";
                } else {
                    b=exec.packet(3,std::lround(line[1].x),std::lround(line[1].y),exec.check_heading,true);
                    why="底盘测试 · 固定初始朝向";
                }
            }
            if (mcu.fd >= 0) {
                try { mcu.send(b); }
                catch (...) { goal.reset(); located=false; mcu.reset(); }
            }
        }
        if (advisory && mcu.fd >= 0) {
            bool ok = fresh() && valid() && mapped && line.size() > 1 && dist(car, *goal) > 40;
            try {
                mcu.send(reply(fpseq++, ok ? line[1] : P{}, ok));
            } catch (...) {
                mcu.reset();
                located = false;
            }
        }
        Text t;
        t.data = json(false);
        statePub->publish(t);
    }

    bool drive_check_available() const {
        const double t=tick();
        return mcu.fd>=0 && exec.drive_check_ready(t) && valid() && fresh() &&
               mapped && !once && t-latest<.35 && t-poseTime<.15;
    }

    /**
 * @brief 序列化场地状态。
 *
 * @param[in]  full  是否附带逐点坐标及质量值
 *
 * @return 网页状态 JSON
 */
    std::string json(bool full) {
        std::ostringstream o;
        auto xy = [&](P v) {
            o << '[' << lround(v.x) << ',' << lround(v.y) << ']';
        };
        o << "{\"msg\":" << quote(status) << ",\"ports\":[" << quote(port)
          << "],\"port\":" << quote(port) << ",\"link\":" << quote(link)
          << ",\"drive_check\":" << (drive_check ? "true" : "false")
          << ",\"why\":" << quote(why) << ",\"fw\":" << quote(firmware)
          << ",\"fresh\":" << (fresh() ? "true" : "false") << ",\"rounds\":" << rounds
          << ",\"bad\":" << loss + decoder.bad << ",\"hz\":" << rate << ",\"radius\":" << radius
          << ",\"zone\":" << zone << ",\"mobile\":" << (mapped ? "true" : "false")
          << ",\"targets\":" << (mapped ? "[]" : targets) << ",\"car\":";
        if (valid() && mapped)
            o << "[" << car.x << "," << car.y << "," << car.q << "]";
        else
            o << "null";
        o << ",\"pos\":";
        if (rounds)
            xy(scanner);
        else
            o << "null";
        o << ",\"goal\":";
        if (goal)
            xy(*goal);
        else
            o << "null";
        o << ",\"path\":[";
        bool comma = false;
        if (fresh() && valid())
            for (auto v : line) {
                if (comma)
                    o << ',';
                xy(v);
                comma = true;
            }
        o << "],\"points\":[";
        comma = false;
        if (full)
            for (auto v : points) {
                if (comma)
                    o << ',';
                o << "[" << lround(v.x) << "," << lround(v.y) << "," << v.q << "]";
                comma = true;
            }
        o << "]}";
        return o.str();
    }

    /**
 * @brief 分派本地调试请求。
 *
 * @param[in]  h  小写请求头
 * @param[in]  b  原始请求正文
 *
 * @return 页面或 JSON，空串表示拒绝请求
 */
    std::string handle(const std::string &h, const std::string &b) {
        if (h.find("get / ") == 0)
            return html;
        if (h.find("get /state ") == 0)
            return json(true);
        if (h.find("\r\norigin: http://127.0.0.1:8788\r\n") == std::string::npos ||
            h.find("\r\nx-pi: scan\r\n") == std::string::npos)
            return {};
        if (h.find("post /goal ") == 0) {
            if(execute) return {};
            if (b == "[]")
                goal.reset();
            else {
                std::smatch v;
                if (!std::regex_match(b, v, std::regex("\\[([0-9]{1,4}),([0-9]{1,4})\\]")))
                    return {};
                double x = stod(v[1].str()), y = stod(v[2].str());
                if (x > 2400 || y > 2400)
                    return {};
                if (drive_check && (!drive_check_available() || (exec.flags & 8) ||
                                    plan(car,{x,y},points,radius).empty())) return {};
                goal = P{x, y};
            }
            line.clear();
            return "{}";
        }
        if (h.find("post /run ") == 0) {
            for (int z : {1, 2})
                for (std::string mode : {"stop", "live", "once"}) {
                    if (b !=
                        "[" + quote(port) + "," + std::to_string(z) + "," + quote(mode) + "]")
                        continue;
                    if (mode == "stop") {
                        if (drive_check) goal.reset();
                        stop("已停止");
                    }
                    else if (lidar.fd >= 0 || (calibrated && z != zone))
                        return {};
                    else
                        try {
                            begin(mode == "once", z);
                        } catch (const std::exception &e) {
                            stop(e.what());
                        }
                    return "{}";
                }
        }
        return {};
    }
};

/**
 * @brief 初始化 ROS 2 并运行赛场节点。
 *
 * @param[in]  argc  参数数量
 * @param[in]  argv  参数数组
 *
 * @return 进程退出码
 */
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<Field>());
    } catch (const std::exception &e) {
        fprintf(stderr, "%s\n", e.what());
        return 1;
    }
    if (rclcpp::ok())
        rclcpp::shutdown();
    return 0;
}
