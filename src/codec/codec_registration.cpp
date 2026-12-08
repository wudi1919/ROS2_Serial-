// 统一注册所有内置 Codec
#include "ros2_universal_serial/codec/codec_registry.hpp"

#include "ros2_universal_serial/codec/cmd_vel_codec.hpp"
#include "ros2_universal_serial/codec/imu_codec.hpp"
#include "ros2_universal_serial/codec/joint_state_codec.hpp"
#include "ros2_universal_serial/codec/odom_codec.hpp"

namespace serial_driver
{
namespace
{
const bool g_reg_cmd_vel =
  (CodecRegistry::instance().add(
    "CmdVelCodec", [] {return std::make_shared<CmdVelCodec>();}), true);
const bool g_reg_odom =
  (CodecRegistry::instance().add(
    "OdomCodec", [] {return std::make_shared<OdomCodec>();}), true);
const bool g_reg_imu =
  (CodecRegistry::instance().add(
    "ImuCodec", [] {return std::make_shared<ImuCodec>();}), true);
const bool g_reg_joint =
  (CodecRegistry::instance().add(
    "JointStateCodec", [] {return std::make_shared<JointStateCodec>();}), true);
}
}
