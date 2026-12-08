#include "ros2_universal_serial/ros_interface/publisher_manager.hpp"

#include "ros2_universal_serial/codec/codec_registry.hpp"

namespace serial_driver
{

PublisherManager::PublisherManager(rclcpp::Node & node)
: node_(node) {}

size_t PublisherManager::create(const std::vector<PacketConfig> & packets, std::string & err)
{
  size_t n = 0;
  for (const auto & p : packets) {
    if (p.direction != Direction::kRx) {continue;}

    auto codec = CodecRegistry::instance().create(p.codec);
    if (!codec) {
      err = "创建 codec 失败: " + p.codec;
      return n;
    }

    Route r;
    r.cfg = p;
    r.codec = codec;
    r.pub = codec->advertise(node_, p.topic, p.qos_depth);
    routes_[p.id] = std::move(r);
    ++n;
  }
  return n;
}

bool PublisherManager::dispatch(const Frame & f)
{
  auto it = routes_.find(f.id);
  if (it == routes_.end()) {return false;}

  auto msg = it->second.codec->decode(f.payload);
  if (!msg) {return false;}

  it->second.codec->publish(it->second.pub, msg);
  return true;
}

}
