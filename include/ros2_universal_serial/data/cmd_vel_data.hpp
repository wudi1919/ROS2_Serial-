#pragma once
namespace serial_driver
{
// 速度指令：与 ROS 无关的纯数据
struct CmdVelData
{
  float linear_x{0.0f};    // m/s
  float linear_y{0.0f};    // m/s
  float angular_z{0.0f};   // rad/s
};
}
