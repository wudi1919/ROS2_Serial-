#pragma once
namespace serial_driver
{
// IMU
struct ImuData
{
  float ax{0.0f}, ay{0.0f}, az{0.0f};   // m/s^2
  float gx{0.0f}, gy{0.0f}, gz{0.0f};   // rad/s
};
}
