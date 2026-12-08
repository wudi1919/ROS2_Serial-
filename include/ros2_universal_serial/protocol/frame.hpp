#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace serial_driver
{
// CRC 算法
enum class CrcType : uint8_t
{
  kNone = 0,
  kCrc8Atm = 1,       // poly 0x07, init 0x00
  kCrc16Modbus = 2,   // poly 0xA001(反射), init 0xFFFF
  kCrc8Dallas = 3,    // poly 0x31(反射 0x8C), init 0x00
};

// CRC 覆盖范围
enum class CrcRange : uint8_t
{
  kAll = 0,           // SOF..PAYLOAD
  kPayload = 1,       // 只算 PAYLOAD
};

// 帧格式配置
struct ProtocolConfig
{
  uint8_t sof{0xAA};
  uint8_t version{0x01};
  CrcType crc_type{CrcType::kCrc8Atm};
  CrcRange crc_range{CrcRange::kAll};
  size_t max_payload{250};
};

// 一帧业务数据
struct Frame
{
  uint8_t id{0};
  uint8_t seq{0};
  std::vector<uint8_t> payload;
};

// 固定头长度: SOF VERSION ID SEQ LEN
inline constexpr size_t kFrameHeaderSize = 5;
}
