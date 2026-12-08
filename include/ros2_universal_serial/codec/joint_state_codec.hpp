#pragma once
#include <vector>

#include <sensor_msgs/msg/joint_state.hpp>

#include "ros2_universal_serial/codec/codec_base.hpp"
#include "ros2_universal_serial/data/joint_state_data.hpp"

namespace serial_driver
{
// JointStateData <-> sensor_msgs/JointState
// 布局: 6 × float32 小端，24 字节（只要 position 前 6 个）
class JointStateCodec : public TypedCodec<sensor_msgs::msg::JointState>
{
public:
  const char * name() const override {return "JointStateCodec";}

protected:
  std::vector<uint8_t> pack(const sensor_msgs::msg::JointState & m) override;
  bool unpack(const std::vector<uint8_t> & p, sensor_msgs::msg::JointState & m) override;
};
}
