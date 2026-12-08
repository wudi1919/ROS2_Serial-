#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "usart_crc/crc.hpp"

namespace usart_protocol
{
// CRC 覆盖范围
enum class CrcRange : uint8_t
{
  kAll = 0,       // SOF..PAYLOAD
  kPayload = 1,   // 只算 PAYLOAD
};

// 帧格式配置
struct ProtocolConfig
{
  uint8_t sof{0xAA};
  uint8_t version{0x01};
  usart_crc::Type crc_type{usart_crc::Type::kCrc8Atm};
  CrcRange crc_range{CrcRange::kAll};
  size_t max_payload{250};
};

// 一帧数据
struct Frame
{
  uint8_t id{0};
  uint8_t seq{0};
  std::vector<uint8_t> payload;
};

// SOF VERSION ID SEQ LEN
inline constexpr size_t kHeaderSize = 5;
}
