#include "ros2_universal_serial/ros_interface/subscriber_manager.hpp"

#include "ros2_universal_serial/codec/codec_registry.hpp"

namespace serial_driver
{

SubscriberManager::SubscriberManager(rclcpp::Node & node, TxBuffer & tx_buffer)
: node_(node), tx_buffer_(tx_buffer) {}

size_t SubscriberManager::create(const std::vector<PacketConfig> & packets, std::string & err)
{
  size_t n = 0;
  for (const auto & p : packets) {
    if (p.direction != Direction::kTx) {continue;}

    auto codec = CodecRegistry::instance().create(p.codec);
    if (!codec) {
      err = "创建 codec 失败: " + p.codec;
      return n;
    }

    Entry e;
    e.cfg = p;
    e.codec = codec;
    e.sub = codec->subscribe(
      node_, p.topic, p.qos_depth,
      [this, id = p.id, codec](const std::shared_ptr<const void> & msg) {
        Frame f;
        f.id = id;
        f.payload = codec->encode(msg);
        tx_buffer_.push(f);
      });
    entries_.push_back(std::move(e));
    ++n;
  }
  return n;
}

}
