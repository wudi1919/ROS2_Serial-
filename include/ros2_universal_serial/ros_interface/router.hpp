#pragma once
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ros2_universal_serial/codec/codec_base.hpp"
#include "ros2_universal_serial/protocol/frame.hpp"

namespace serial_driver
{
enum class Direction : uint8_t
{
  kTx = 0,   // 话题 -> 串口
  kRx = 1,   // 串口 -> 话题
};

// 一个通讯包的配置
struct PacketConfig
{
  std::string name;
  uint8_t id{0};
  Direction direction{Direction::kRx};
  std::string topic;
  std::string codec;
  size_t qos_depth{10};
};

// 分包配置（不含串口与协议，那部分在 node 里读）
struct RouterConfig
{
  std::vector<PacketConfig> packets;
};

// 校验：ID 唯一、codec 已注册、方向合法
bool validate_router_config(const RouterConfig & cfg, std::string & err);
}
