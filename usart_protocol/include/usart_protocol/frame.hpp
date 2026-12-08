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

// 帧头固定布局：SOF VERSION ID SEQ LEN
inline constexpr size_t kOffsetSof = 0;
inline constexpr size_t kOffsetVersion = 1;
inline constexpr size_t kOffsetId = 2;
inline constexpr size_t kOffsetSeq = 3;
inline constexpr size_t kOffsetLen = 4;
inline constexpr size_t kHeaderSize = 5;

static_assert(kOffsetSof == 0, "SOF 必须在第 0 字节");
static_assert(kOffsetVersion == 1, "VERSION 必须在第 1 字节");
static_assert(kOffsetId == 2, "ID 必须在第 2 字节");
static_assert(kOffsetSeq == 3, "SEQ 必须在第 3 字节");
static_assert(kOffsetLen == 4, "LEN 必须在第 4 字节");
static_assert(kHeaderSize == 5, "帧头必须是 5 字节");
static_assert(sizeof(uint8_t) == 1, "uint8_t 必须是 1 字节");
}
