#pragma once
#include <vector>

#include <geometry_msgs/msg/twist.hpp>

#include "ros2_universal_serial/codec/codec_base.hpp"
#include "ros2_universal_serial/data/cmd_vel_data.hpp"

namespace serial_driver
{
// Twist <-> CmdVelData
// 布局: [float32 linear_x][float32 linear_y][float32 angular_z]  小端，12 字节
class CmdVelCodec : public TypedCodec<geometry_msgs::msg::Twist>
{
public:
  const char * name() const override {return "CmdVelCodec";}

protected:
  std::vector<uint8_t> pack(const geometry_msgs::msg::Twist & m) override;
  bool unpack(const std::vector<uint8_t> & p, geometry_msgs::msg::Twist & m) override;
};
}
