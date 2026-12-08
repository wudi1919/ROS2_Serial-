// =============================================================================
// test_crc.cpp —— CRC 算法单元测试
//
// 关键原则：用独立逐位实现做参照，不用库自己的结果验证自己。
// =============================================================================
#include <gtest/gtest.h>

#include <cstdint>

#include "usart_crc/crc.hpp"

namespace
{
// 独立参照实现（与库内算法分开写）
uint8_t ref_crc8_atm(const uint8_t * d, size_t n)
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

uint16_t ref_crc16_modbus(const uint8_t * d, size_t n)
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

uint8_t ref_crc8_dallas(const uint8_t * d, size_t n)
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
}  // namespace

TEST(Crc, Crc8AtmMatchesReference)
{
  const uint8_t d[] = {0x11, 0x22, 0x33, 0x44};
  EXPECT_EQ(usart_crc::crc8_atm(d, sizeof(d)), ref_crc8_atm(d, sizeof(d)));
}

TEST(Crc, Crc16ModbusMatchesReference)
{
  const uint8_t d[] = {0xAA, 0x01, 0x41, 0x00, 0x0C};
  EXPECT_EQ(usart_crc::crc16_modbus(d, sizeof(d)), ref_crc16_modbus(d, sizeof(d)));
}

TEST(Crc, Crc8DallasMatchesReference)
{
  const uint8_t d[] = {0xC0, 0xD0, 0x04, 0x00};
  EXPECT_EQ(usart_crc::crc8_dallas(d, sizeof(d)), ref_crc8_dallas(d, sizeof(d)));
}

TEST(Crc, EmptyInputIsInitValue)
{
  // init 0x00 的算法，空输入就是 0
  EXPECT_EQ(usart_crc::crc8_atm(nullptr, 0), 0x00);
  EXPECT_EQ(usart_crc::crc8_dallas(nullptr, 0), 0x00);
  EXPECT_EQ(usart_crc::crc16_modbus(nullptr, 0), 0xFFFF);
}

TEST(Crc, LengthPerType)
{
  EXPECT_EQ(usart_crc::length(usart_crc::Type::kNone), 0u);
  EXPECT_EQ(usart_crc::length(usart_crc::Type::kCrc8Atm), 1u);
  EXPECT_EQ(usart_crc::length(usart_crc::Type::kCrc8Dallas), 1u);
  EXPECT_EQ(usart_crc::length(usart_crc::Type::kCrc16Modbus), 2u);
}

TEST(Crc, ComputeDispatchesByType)
{
  const uint8_t d[] = {0x01, 0x02, 0x03};
  EXPECT_EQ(usart_crc::compute(usart_crc::Type::kCrc8Atm, d, sizeof(d)),
    usart_crc::crc8_atm(d, sizeof(d)));
  EXPECT_EQ(usart_crc::compute(usart_crc::Type::kCrc16Modbus, d, sizeof(d)),
    usart_crc::crc16_modbus(d, sizeof(d)));
  EXPECT_EQ(usart_crc::compute(usart_crc::Type::kNone, d, sizeof(d)), 0u);
}

TEST(Crc, StringRoundTrip)
{
  for (const char * s : {"none", "crc8_atm", "crc16_modbus", "crc8_dallas"}) {
    usart_crc::Type t;
    ASSERT_TRUE(usart_crc::from_string(s, t)) << s;
    EXPECT_STREQ(usart_crc::to_string(t), s);
  }
  usart_crc::Type t;
  EXPECT_FALSE(usart_crc::from_string("crc32", t));
}

TEST(Crc, DifferentAlgorithmsDifferentValues)
{
  const uint8_t d[] = {0xC0, 0x50, 0x00, 0x11, 0x22, 0x33, 0x44};
  EXPECT_NE(usart_crc::crc8_atm(d, sizeof(d)), usart_crc::crc8_dallas(d, sizeof(d)));
}
