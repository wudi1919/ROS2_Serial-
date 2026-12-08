#include "ros2_universal_serial/codec/joint_state_codec.hpp"

namespace serial_driver
{

std::vector<uint8_t> JointStateCodec::pack(const sensor_msgs::msg::JointState & m)
{
  std::vector<uint8_t> out;
  out.reserve(kJointCount * 4);
  for (size_t i = 0; i < kJointCount; ++i) {
    const float v = (i < m.position.size()) ? static_cast<float>(m.position[i]) : 0.0f;
    put_f32_le(out, v);
  }
  return out;
}

bool JointStateCodec::unpack(const std::vector<uint8_t> & p, sensor_msgs::msg::JointState & m)
{
  if (p.size() != kJointCount * 4) {return false;}
  m.position.resize(kJointCount);
  m.name.clear();
  for (size_t i = 0; i < kJointCount; ++i) {
    m.position[i] = get_f32_le(p, i * 4);
    m.name.push_back("joint" + std::to_string(i + 1));
  }
  return true;
}

}

