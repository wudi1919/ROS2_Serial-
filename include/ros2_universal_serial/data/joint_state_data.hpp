#pragma once
#include <array>
#include <cstddef>
namespace serial_driver
{
// 关节状态：固定 6 个关节
inline constexpr size_t kJointCount = 6;

struct JointStateData
{
  std::array<float, kJointCount> position{};
};
}
