#include "ros2_universal_serial/codec/odom_codec.hpp"

#include <cmath>

namespace serial_driver
{

std::vector<uint8_t> OdomCodec::pack(const nav_msgs::msg::Odometry & m)
{
  // yaw 从四元数取（只用 z/w 简化）
  const auto & q = m.pose.pose.orientation;
  const float yaw = static_cast<float>(std::atan2(2.0 * (q.w * q.z), 1.0 - 2.0 * q.z * q.z));

  std::vector<uint8_t> out;
  out.reserve(20);
  put_f32_le(out, static_cast<float>(m.pose.pose.position.x));
  put_f32_le(out, static_cast<float>(m.pose.pose.position.y));
  put_f32_le(out, yaw);
  put_f32_le(out, static_cast<float>(m.twist.twist.linear.x));
  put_f32_le(out, static_cast<float>(m.twist.twist.angular.z));
  return out;
}

bool OdomCodec::unpack(const std::vector<uint8_t> & p, nav_msgs::msg::Odometry & m)
{
  if (p.size() != 20) {return false;}
  m.pose.pose.position.x = get_f32_le(p, 0);
  m.pose.pose.position.y = get_f32_le(p, 4);
  const float yaw = get_f32_le(p, 8);
  m.pose.pose.orientation.z = std::sin(yaw * 0.5);
  m.pose.pose.orientation.w = std::cos(yaw * 0.5);
  m.twist.twist.linear.x = get_f32_le(p, 12);
  m.twist.twist.angular.z = get_f32_le(p, 16);
  return true;
}

}

