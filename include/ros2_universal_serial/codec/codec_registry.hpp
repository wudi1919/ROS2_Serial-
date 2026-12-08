#pragma once
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "ros2_universal_serial/codec/codec_base.hpp"

namespace serial_driver
{
// Codec 注册表：名字 -> 工厂
class CodecRegistry
{
public:
  using Factory = std::function<std::shared_ptr<Codec>()>;

  static CodecRegistry & instance()
  {
    static CodecRegistry inst;
    return inst;
  }

  void add(const std::string & name, Factory f) {makers_[name] = std::move(f);}

  std::shared_ptr<Codec> create(const std::string & name) const
  {
    auto it = makers_.find(name);
    return (it == makers_.end()) ? nullptr : it->second();
  }

  bool has(const std::string & name) const {return makers_.count(name) > 0;}

  std::vector<std::string> names() const
  {
    std::vector<std::string> out;
    for (const auto & kv : makers_) {out.push_back(kv.first);}
    return out;
  }

private:
  std::map<std::string, Factory> makers_;
};

#define SERIAL_DRIVER_REGISTER_CODEC(NAME, CLS)                              \
  static const bool g_codec_reg_##CLS =                                      \
    (serial_driver::CodecRegistry::instance().add(NAME, [] {                 \
      return std::make_shared<CLS>();                                        \
    }), true)
}
