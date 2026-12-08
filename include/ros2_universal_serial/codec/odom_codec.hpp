#pragma once
#include <vector>

#include <nav_msgs/msg/odometry.hpp>

#include "ros2_universal_serial/codec/codec_base.hpp"
#include "ros2_universal_serial/data/odom_data.hpp"

namespace serial_driver
{
// OdomData <-> nav_msgs/Odometry
// 布局: [x][y][yaw][vx][wz] 各 float32 小端，20 字节
class OdomCodec : public TypedCodec<nav_msgs::msg::Odometry>
{
public:
  const char * name() const override {return "OdomCodec";}

protected:
  std::vector<uint8_t> pack(const nav_msgs::msg::Odometry & m) override;
  bool unpack(const std::vector<uint8_t> & p, nav_msgs::msg::Odometry & m) override;
};
}
