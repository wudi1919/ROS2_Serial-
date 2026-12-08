// =============================================================================
// cmd_vel_guard.cpp —— 速度指令保护
//
//   /cmd_vel (Twist) ──限幅──> /cmd_vel_safe ──> codec_node ──> 串口
//
// 三个保护：
//   1. 限幅：max_linear_x / max_linear_y / max_angular_z
//   2. 超时零速：cmd_timeout 秒没收到指令就发 0
//   3. 零速心跳：超时期间每 zero_resend_period 秒重发一次 0
// =============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

using namespace std::chrono_literals;
using Twist = geometry_msgs::msg::Twist;

class CmdVelGuard : public rclcpp::Node
{
public:
  CmdVelGuard()
  : rclcpp::Node("cmd_vel_guard")
  {
    max_vx_ = declare_parameter<double>("max_linear_x", 1.0);
    max_vy_ = declare_parameter<double>("max_linear_y", 1.0);
    max_wz_ = declare_parameter<double>("max_angular_z", 3.0);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.5);
    zero_period_ = declare_parameter<double>("zero_resend_period", 0.5);
    const auto in_topic = declare_parameter<std::string>("input_topic", "/cmd_vel");
    const auto out_topic = declare_parameter<std::string>("output_topic", "/cmd_vel_safe");

    validate();

    pub_ = create_publisher<Twist>(out_topic, 10);
    sub_ = create_subscription<Twist>(
      in_topic, 10, [this](Twist::SharedPtr m) {on_cmd(*m);});

    last_cmd_ = now();
    last_zero_ = now() - rclcpp::Duration::from_seconds(zero_period_);
    timer_ = create_wall_timer(100ms, [this]() {on_watchdog();});

    RCLCPP_INFO(
      get_logger(),
      "cmd_vel_guard 启动: %s -> %s | 限幅 vx<=%.2f vy<=%.2f wz<=%.2f | "
      "超时 %.2fs 零速 | 心跳 %.2fs",
      in_topic.c_str(), out_topic.c_str(), max_vx_, max_vy_, max_wz_,
      cmd_timeout_, zero_period_);
  }

private:
  void validate() const
  {
    auto positive = [](const char * name, double v) {
        if (!std::isfinite(v) || v <= 0.0) {
          throw std::invalid_argument(std::string(name) + " 必须是正数（当前 " +
                  std::to_string(v) + "）");
        }
      };
    auto non_negative = [](const char * name, double v) {
        if (!std::isfinite(v) || v < 0.0) {
          throw std::invalid_argument(std::string(name) + " 不能为负（当前 " +
                  std::to_string(v) + "）");
        }
      };
    positive("max_linear_x", max_vx_);
    positive("max_linear_y", max_vy_);
    positive("max_angular_z", max_wz_);
    non_negative("cmd_timeout", cmd_timeout_);
    non_negative("zero_resend_period", zero_period_);
  }

  static double clamp(double v, double lim)
  {
    return std::max(-std::fabs(lim), std::min(v, std::fabs(lim)));
  }

  void publish_safe(double vx, double vy, double wz)
  {
    Twist out;
    out.linear.x = clamp(vx, max_vx_);
    out.linear.y = clamp(vy, max_vy_);
    out.angular.z = clamp(wz, max_wz_);
    pub_->publish(out);
  }

  void on_cmd(const Twist & m)
  {
    last_cmd_ = now();
    const bool clamped =
      std::fabs(m.linear.x) > max_vx_ || std::fabs(m.linear.y) > max_vy_ ||
      std::fabs(m.angular.z) > max_wz_;

    publish_safe(m.linear.x, m.linear.y, m.angular.z);

    if (clamped) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "限幅: 收到 vx=%.2f vy=%.2f wz=%.2f", m.linear.x, m.linear.y, m.angular.z);
    }
  }

  void on_watchdog()
  {
    if (cmd_timeout_ <= 0.0) {return;}          // 0 表示关闭看门狗
    const double idle = (now() - last_cmd_).seconds();
    if (idle <= cmd_timeout_) {return;}

    if ((now() - last_zero_).seconds() >= zero_period_) {
      publish_safe(0.0, 0.0, 0.0);
      last_zero_ = now();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "%.1fs 没收到速度指令，已下发零速", idle);
    }
  }

  double max_vx_{1.0}, max_vy_{1.0}, max_wz_{3.0};
  double cmd_timeout_{0.5}, zero_period_{0.5};
  rclcpp::Time last_cmd_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_zero_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<Twist>::SharedPtr pub_;
  rclcpp::Subscription<Twist>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CmdVelGuard>());
  } catch (const std::exception & e) {
    fprintf(stderr, "启动失败: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
