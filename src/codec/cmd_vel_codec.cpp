#include "ros2_universal_serial/codec/cmd_vel_codec.hpp"

namespace serial_driver
{

std::vector<uint8_t> CmdVelCodec::pack(const geometry_msgs::msg::Twist & m)
{
  CmdVelData d;
  d.linear_x = static_cast<float>(m.linear.x);
  d.linear_y = static_cast<float>(m.linear.y);
  d.angular_z = static_cast<float>(m.angular.z);

  std::vector<uint8_t> out;
  out.reserve(12);
  put_f32_le(out, d.linear_x);
  put_f32_le(out, d.linear_y);
  put_f32_le(out, d.angular_z);
  return out;
}

bool CmdVelCodec::unpack(const std::vector<uint8_t> & p, geometry_msgs::msg::Twist & m)
{
  if (p.size() != 12) {return false;}
  m.linear.x = get_f32_le(p, 0);
  m.linear.y = get_f32_le(p, 4);
  m.angular.z = get_f32_le(p, 8);
  return true;
}

}

