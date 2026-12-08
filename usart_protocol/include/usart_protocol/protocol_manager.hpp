#pragma once
#include <cstdint>
#include <vector>

#include "usart_protocol/frame.hpp"

namespace usart_protocol
{
// 只负责组帧 / 拆帧，不感知业务与串口
class ProtocolManager
{
public:
  explicit ProtocolManager(const ProtocolConfig & cfg);

  std::vector<uint8_t> build(const Frame & f) const;

  struct ParseResult
  {
    std::vector<Frame> frames;
    uint32_t crc_errors{0};
    uint32_t len_errors{0};
    uint32_t version_errors{0};
    uint32_t resync_bytes{0};
  };

  ParseResult feed(const uint8_t * data, size_t n);
  void reset();

  const ProtocolConfig & config() const {return cfg_;}

private:
  ProtocolConfig cfg_;
  std::vector<uint8_t> buf_;
};
}
