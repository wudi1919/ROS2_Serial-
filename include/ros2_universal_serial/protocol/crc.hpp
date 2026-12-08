#pragma once
#include <cstddef>
#include <cstdint>

#include "ros2_universal_serial/protocol/frame.hpp"

namespace serial_driver
{
uint8_t crc8_atm(const uint8_t * data, size_t n);
uint8_t crc8_dallas(const uint8_t * data, size_t n);
uint16_t crc16_modbus(const uint8_t * data, size_t n);

// 每种 CRC 占几个字节
size_t crc_length(CrcType type);

// 按类型计算
uint16_t crc_compute(CrcType type, const uint8_t * data, size_t n);
}
