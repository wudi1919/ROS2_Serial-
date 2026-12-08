#include "usart_crc/crc.hpp"

namespace usart_crc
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

size_t length(Type type)
{
  if (type == Type::kNone) {return 0;}
  return (type == Type::kCrc16Modbus) ? 2 : 1;
}

uint16_t compute(Type type, const uint8_t * data, size_t n)
{
  switch (type) {
    case Type::kCrc8Atm: return crc8_atm(data, n);
    case Type::kCrc8Dallas: return crc8_dallas(data, n);
    case Type::kCrc16Modbus: return crc16_modbus(data, n);
    default: return 0;
  }
}

bool from_string(const std::string & s, Type & out)
{
  if (s == "none") {out = Type::kNone; return true;}
  if (s == "crc8_atm") {out = Type::kCrc8Atm; return true;}
  if (s == "crc16_modbus") {out = Type::kCrc16Modbus; return true;}
  if (s == "crc8_dallas") {out = Type::kCrc8Dallas; return true;}
  return false;
}

const char * to_string(Type type)
{
  switch (type) {
    case Type::kNone: return "none";
    case Type::kCrc8Atm: return "crc8_atm";
    case Type::kCrc16Modbus: return "crc16_modbus";
    default: return "crc8_dallas";
  }
}

}
