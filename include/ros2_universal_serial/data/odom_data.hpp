#pragma once
namespace serial_driver
{
// 里程计
struct OdomData
{
  float x{0.0f};           // m
  float y{0.0f};           // m
  float yaw{0.0f};         // rad
  float vx{0.0f};          // m/s
  float wz{0.0f};          // rad/s
};
}
