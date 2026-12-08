#pragma once
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ros2_universal_serial/codec/codec_base.hpp"
#include "ros2_universal_serial/ros_interface/router.hpp"
#include "ros2_universal_serial/transport/tx_buffer.hpp"

namespace serial_driver
{
// 负责 TX 方向：为每个 tx 包建订阅，编码后塞进 TxBuffer
class SubscriberManager
{
public:
  SubscriberManager(rclcpp::Node & node, TxBuffer & tx_buffer);

  // 返回创建的订阅数
  size_t create(const std::vector<PacketConfig> & packets, std::string & err);

private:
  struct Entry
  {
    PacketConfig cfg;
    std::shared_ptr<Codec> codec;
    rclcpp::SubscriptionBase::SharedPtr sub;
  };

  rclcpp::Node & node_;
  TxBuffer & tx_buffer_;
  std::vector<Entry> entries_;
};
}
