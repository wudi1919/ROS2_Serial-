#include "ros2_universal_serial/ros_interface/router.hpp"

#include "ros2_universal_serial/codec/codec_registry.hpp"

namespace serial_driver
{

bool validate_router_config(const RouterConfig & cfg, std::string & err)
{
  std::map<uint8_t, std::string> ids;
  for (const auto & p : cfg.packets) {
    if (p.topic.empty()) {
      err = "packet " + p.name + " 的 topic 为空";
      return false;
    }
    if (!CodecRegistry::instance().has(p.codec)) {
      std::string avail;
      for (const auto & n : CodecRegistry::instance().names()) {avail += n + " ";}
      err = "packet " + p.name + " 的 codec \"" + p.codec +
        "\" 未注册，已注册：" + avail;
      return false;
    }
    auto it = ids.find(p.id);
    if (it != ids.end()) {
      err = "packet id " + std::to_string(p.id) + " 重复：" +
        it->second + " 与 " + p.name;
      return false;
    }
    ids[p.id] = p.name;
  }
  return true;
}

}
