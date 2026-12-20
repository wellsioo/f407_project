/**
 * @file mission.cpp
 * @brief 任务监督节点。仅接收视觉帧、完成回执，发布当前步骤。
 */
#include "mission.hpp"
#include <chrono>
#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

using Text = std_msgs::msg::String;
using Frame = std_msgs::msg::UInt8MultiArray;
using namespace std::chrono_literals;

static int64_t millis() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

class Supervisor : public rclcpp::Node {
public:
    Supervisor() : Node("mission"),
        job(declare_parameter<int>("cx",-1), declare_parameter<int>("cy",-1),
            declare_parameter<int>("tolerance",10)) {
        status = create_publisher<Text>("mission/status", 1);
        vision = create_subscription<Frame>("mission/vision", 1,
            [this](Frame::ConstSharedPtr msg) {
                const auto& b = msg->data;
                if (job.state()=="idle") job.start(gx::task_code(b),millis());
                else job.observe(b,millis());
            });
        result = create_subscription<Text>("mission/result", 1,
            [this](Text::ConstSharedPtr msg) {
                const auto id = std::to_string(job.sequence());
                if (msg->data == id+" ok" || msg->data == id+" fail")
                    job.complete(job.sequence(),msg->data == id+" ok",millis());
            });
        timer = create_wall_timer(50ms,[this] {
            job.tick(millis());
            std::ostringstream out;
            out << job.state() << " " << job.sequence();
            if (const auto* s = job.current())
                out << " " << s->action << " " << s->station << " " << s->lap
                    << " " << s->slot << " " << s->color << " " << s->ring;
            Text msg;
            msg.data = out.str();
            status->publish(msg);
        });
    }
private:
    gx::Mission job;
    rclcpp::Publisher<Text>::SharedPtr status;
    rclcpp::Subscription<Frame>::SharedPtr vision;
    rclcpp::Subscription<Text>::SharedPtr result;
    rclcpp::TimerBase::SharedPtr timer;
};

int main(int argc, char** argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<Supervisor>());
    rclcpp::shutdown();
}
