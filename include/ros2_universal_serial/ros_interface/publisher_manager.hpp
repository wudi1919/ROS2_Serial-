#pragma once
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ros2_universal_serial/codec/codec_base.hpp"
#include "ros2_universal_serial/ros_interface/router.hpp"

namespace serial_driver
{
// 负责 RX 方向：为每个 rx 包建发布器，收到帧后解码并发布
class PublisherManager
{
public:
  explicit PublisherManager(rclcpp::Node & node);

  size_t create(const std::vector<PacketConfig> & packets, std::string & err);

  // 收到一帧：按 ID 找 codec，解码失败返回 false
  bool dispatch(const Frame & f);

  bool has_id(uint8_t id) const {return routes_.count(id) > 0;}

private:
  struct Route
  {
    PacketConfig cfg;
    std::shared_ptr<Codec> codec;
    rclcpp::PublisherBase::SharedPtr pub;
  };

  rclcpp::Node & node_;
  std::map<uint8_t, Route> routes_;
};
}
