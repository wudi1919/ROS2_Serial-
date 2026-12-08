// =============================================================================
// bridge_adapt.cpp  ——  Twist <-> 字节 适配节点
//
// 替换 408lib/ROS_Bridge 的 serial_driver_node 时，用它补上"业务层"：
//
//   /cmd_vel (Twist) ──限幅──> 12 字节 ──> /cmd_vel_bytes ──> usart_node
//   /task_status_bytes ──> TaskStatus ──> /task_status
//
// 安全逻辑（对齐原节点）：
//   - 速度限幅：max_linear_x / max_linear_y / max_angular_z
//   - 指令超时：cmd_timeout 秒没收到 /cmd_vel 就发零速
//   - 零速重发：超时期间每 zero_resend_period 秒发一次零速（心跳）
// =============================================================================

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <serial_driver_interfaces/msg/task_status.hpp>

using namespace std::chrono_literals;
using Twist = geometry_msgs::msg::Twist;
using Bytes = std_msgs::msg::UInt8MultiArray;
using TaskStatus = serial_driver_interfaces::msg::TaskStatus;

class BridgeAdapt : public rclcpp::Node
{
public:
  BridgeAdapt()
  : rclcpp::Node("bridge_adapt")
  {
    max_vx_ = declare_parameter<double>("max_linear_x", 1.0);
    max_vy_ = declare_parameter<double>("max_linear_y", 1.0);
    max_wz_ = declare_parameter<double>("max_angular_z", 3.0);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.5);
    zero_period_ = declare_parameter<double>("zero_resend_period", 0.5);
    const auto cmd_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const auto task_out = declare_parameter<std::string>("task_status_topic", "/task_status");

    vel_pub_ = create_publisher<Bytes>("/cmd_vel_bytes", 10);
    task_pub_ = create_publisher<TaskStatus>(task_out, 10);

    cmd_sub_ = create_subscription<Twist>(
      cmd_topic, 10,
      [this](Twist::SharedPtr m) {on_cmd_vel(*m);});

    task_sub_ = create_subscription<Bytes>(
      "/task_status_bytes", 100,
      [this](Bytes::SharedPtr m) {on_task_bytes(*m);});

    last_cmd_ = now();
    last_zero_ = now() - rclcpp::Duration::from_seconds(zero_period_);

    watchdog_ = create_wall_timer(100ms, [this]() {on_watchdog();});

    RCLCPP_INFO(
      get_logger(),
      "bridge_adapt 启动: 限幅 vx<=%.2f vy<=%.2f wz<=%.2f | 超时 %.2fs 零速 | 心跳 %.2fs",
      max_vx_, max_vy_, max_wz_, cmd_timeout_, zero_period_);
  }

private:
  static float clamp(float v, double lim)
  {
    const double l = std::fabs(lim);
    if (v > l) {return static_cast<float>(l);}
    if (v < -l) {return static_cast<float>(-l);}
    return v;
  }

  void publish_velocity(double vx, double vy, double wz, bool zero)
  {
    const float vals[3] = {
      clamp(static_cast<float>(vx), max_vx_),
      clamp(static_cast<float>(vy), max_vy_),
      clamp(static_cast<float>(wz), max_wz_),
    };
    Bytes out;
    out.data.resize(sizeof(vals));
    std::memcpy(out.data.data(), vals, sizeof(vals));   // x86 小端 == 他们协议
    vel_pub_->publish(out);
  }

  void on_cmd_vel(const Twist & m)
  {
    last_cmd_ = now();
    publish_velocity(m.linear.x, m.linear.y, m.angular.z, false);
  }

  void on_watchdog()
  {
    const double idle = (now() - last_cmd_).seconds();
    if (idle <= cmd_timeout_) {
      return;
    }
    if ((now() - last_zero_).seconds() >= zero_period_) {
      publish_velocity(0.0, 0.0, 0.0, true);
      last_zero_ = now();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "%.1fs 没收到 /cmd_vel，已下发零速", idle);
    }
  }

  void on_task_bytes(const Bytes & m)
  {
    if (m.data.size() < 4) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "task_status 只有 %zu 字节，忽略",
        m.data.size());
      return;
    }
    TaskStatus s;
    s.header.stamp = now();
    s.task_id = static_cast<uint16_t>(m.data[0] | (m.data[1] << 8));
    s.status = m.data[2];
    s.result_code = m.data[3];
    task_pub_->publish(s);
    RCLCPP_INFO(
      get_logger(), "task_status: id=%u status=%u code=%u",
      s.task_id, s.status, s.result_code);
  }

  double max_vx_{1.0}, max_vy_{1.0}, max_wz_{3.0};
  double cmd_timeout_{0.5}, zero_period_{0.5};
  rclcpp::Time last_cmd_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_zero_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<Bytes>::SharedPtr vel_pub_;
  rclcpp::Publisher<TaskStatus>::SharedPtr task_pub_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<Bytes>::SharedPtr task_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BridgeAdapt>());
  rclcpp::shutdown();
  return 0;
}
