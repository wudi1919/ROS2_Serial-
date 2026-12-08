#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

namespace usart_crc
{
// 支持的 CRC 算法
enum class Type : uint8_t
{
  kNone = 0,
  kCrc8Atm = 1,       // poly 0x07, init 0x00, 不反转
  kCrc16Modbus = 2,   // poly 0xA001(反射), init 0xFFFF
  kCrc8Dallas = 3,    // poly 0x31(反射 0x8C), init 0x00
};

uint8_t crc8_atm(const uint8_t * data, size_t n);
uint16_t crc16_modbus(const uint8_t * data, size_t n);
uint8_t crc8_dallas(const uint8_t * data, size_t n);

// CRC 占几个字节
size_t length(Type type);

// 按类型计算，结果按低字节在前写入
uint16_t compute(Type type, const uint8_t * data, size_t n);

// 配置字符串 -> 类型；失败返回 false
bool from_string(const std::string & s, Type & out);

// 类型 -> 配置字符串
const char * to_string(Type type);
}
