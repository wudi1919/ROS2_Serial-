#pragma once
#include <cstdint>
#include <vector>

#include "ros2_universal_serial/protocol/frame.hpp"

namespace serial_driver
{
// 只负责组帧 / 拆帧，不感知业务
class ProtocolManager
{
public:
  explicit ProtocolManager(const ProtocolConfig & cfg);

  // 组帧
  std::vector<uint8_t> build(const Frame & f) const;

  // 拆帧结果
  struct ParseResult
  {
    std::vector<Frame> frames;
    uint32_t crc_errors{0};
    uint32_t len_errors{0};
    uint32_t version_errors{0};
    uint32_t resync_bytes{0};
  };

  // 喂字节，返回已完成的帧
  ParseResult feed(const uint8_t * data, size_t n);

  void reset();
  const ProtocolConfig & config() const {return cfg_;}

private:
  ProtocolConfig cfg_;
  std::vector<uint8_t> buf_;   // 连续字节流缓存
};
}
