#include "ros2_universal_serial/codec/imu_codec.hpp"

namespace serial_driver
{

std::vector<uint8_t> ImuCodec::pack(const sensor_msgs::msg::Imu & m)
{
  std::vector<uint8_t> out;
  out.reserve(24);
  put_f32_le(out, static_cast<float>(m.linear_acceleration.x));
  put_f32_le(out, static_cast<float>(m.linear_acceleration.y));
  put_f32_le(out, static_cast<float>(m.linear_acceleration.z));
  put_f32_le(out, static_cast<float>(m.angular_velocity.x));
  put_f32_le(out, static_cast<float>(m.angular_velocity.y));
  put_f32_le(out, static_cast<float>(m.angular_velocity.z));
  return out;
}

bool ImuCodec::unpack(const std::vector<uint8_t> & p, sensor_msgs::msg::Imu & m)
{
  if (p.size() != 24) {return false;}
  m.linear_acceleration.x = get_f32_le(p, 0);
  m.linear_acceleration.y = get_f32_le(p, 4);
  m.linear_acceleration.z = get_f32_le(p, 8);
  m.angular_velocity.x = get_f32_le(p, 12);
  m.angular_velocity.y = get_f32_le(p, 16);
  m.angular_velocity.z = get_f32_le(p, 20);
  return true;
}

}

