#pragma once
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace usart_codec
{
// 统一 Codec 接口：ROS 消息 <-> payload 字节
class Codec
{
public:
  virtual ~Codec() = default;
  virtual const char * name() const = 0;

  virtual std::vector<uint8_t> encode(const std::shared_ptr<const void> & msg) = 0;
  virtual std::shared_ptr<void> decode(const std::vector<uint8_t> & payload) = 0;

  virtual rclcpp::SubscriptionBase::SharedPtr subscribe(
    rclcpp::Node & node, const std::string & topic, size_t qos,
    std::function<void(const std::shared_ptr<const void> &)> on_msg) = 0;

  virtual rclcpp::PublisherBase::SharedPtr advertise(
    rclcpp::Node & node, const std::string & topic, size_t qos) = 0;

  virtual void publish(
    const rclcpp::PublisherBase::SharedPtr & pub,
    const std::shared_ptr<const void> & msg) = 0;
};

template<typename MsgT>
class TypedCodec : public Codec
{
public:
  std::vector<uint8_t> encode(const std::shared_ptr<const void> & m) override
  {
    return pack(*std::static_pointer_cast<const MsgT>(m));
  }

  std::shared_ptr<void> decode(const std::vector<uint8_t> & p) override
  {
    auto msg = std::make_shared<MsgT>();
    if (!unpack(p, *msg)) {return nullptr;}
    return msg;
  }

  rclcpp::SubscriptionBase::SharedPtr subscribe(
    rclcpp::Node & node, const std::string & topic, size_t qos,
    std::function<void(const std::shared_ptr<const void> &)> cb) override
  {
    return node.create_subscription<MsgT>(
      topic, qos,
      [cb](typename MsgT::ConstSharedPtr m) {
        cb(std::static_pointer_cast<const void>(m));
      });
  }

  rclcpp::PublisherBase::SharedPtr advertise(
    rclcpp::Node & node, const std::string & topic, size_t qos) override
  {
    return node.create_publisher<MsgT>(topic, qos);
  }

  void publish(
    const rclcpp::PublisherBase::SharedPtr & pub,
    const std::shared_ptr<const void> & msg) override
  {
    auto p = std::dynamic_pointer_cast<rclcpp::Publisher<MsgT>>(pub);
    if (p) {p->publish(*std::static_pointer_cast<const MsgT>(msg));}
  }

protected:
  virtual std::vector<uint8_t> pack(const MsgT & m) = 0;
  virtual bool unpack(const std::vector<uint8_t> & p, MsgT & m) = 0;
};

// 小端 float32（显式逐字节，不依赖 struct 布局）
inline void put_f32_le(std::vector<uint8_t> & out, float v)
{
  uint32_t u;
  std::memcpy(&u, &v, sizeof(u));
  out.push_back(static_cast<uint8_t>(u & 0xFF));
  out.push_back(static_cast<uint8_t>((u >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>((u >> 16) & 0xFF));
  out.push_back(static_cast<uint8_t>((u >> 24) & 0xFF));
}

inline float get_f32_le(const std::vector<uint8_t> & p, size_t off)
{
  const uint32_t u = static_cast<uint32_t>(p[off]) |
    (static_cast<uint32_t>(p[off + 1]) << 8) |
    (static_cast<uint32_t>(p[off + 2]) << 16) |
    (static_cast<uint32_t>(p[off + 3]) << 24);
  float f;
  std::memcpy(&f, &u, sizeof(f));
  return f;
}
}
