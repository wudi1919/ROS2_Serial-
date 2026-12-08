#pragma once
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "usart_codec/codec_base.hpp"

namespace usart_codec
{
// 名字 -> Codec 工厂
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
}
