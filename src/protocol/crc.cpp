#include "ros2_universal_serial/protocol/crc.hpp"

namespace serial_driver
{

uint8_t crc8_atm(const uint8_t * d, size_t n)
{
  uint8_t c = 0x00;
  for (size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) {
      c = (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ 0x07)
                     : static_cast<uint8_t>(c << 1);
    }
  }
  return c;
}

uint8_t crc8_dallas(const uint8_t * d, size_t n)
{
  uint8_t c = 0x00;
  for (size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) {
      c = (c & 1) ? static_cast<uint8_t>((c >> 1) ^ 0x8C)
                  : static_cast<uint8_t>(c >> 1);
    }
  }
  return c;
}

uint16_t crc16_modbus(const uint8_t * d, size_t n)
{
  uint16_t c = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) {
      c = (c & 1) ? static_cast<uint16_t>((c >> 1) ^ 0xA001)
                  : static_cast<uint16_t>(c >> 1);
    }
  }
  return c;
}

size_t crc_length(CrcType type)
{
  if (type == CrcType::kNone) {return 0;}
  return (type == CrcType::kCrc16Modbus) ? 2 : 1;
}

uint16_t crc_compute(CrcType type, const uint8_t * data, size_t n)
{
  switch (type) {
    case CrcType::kCrc8Atm: return crc8_atm(data, n);
    case CrcType::kCrc8Dallas: return crc8_dallas(data, n);
    case CrcType::kCrc16Modbus: return crc16_modbus(data, n);
    default: return 0;
  }
}

}
