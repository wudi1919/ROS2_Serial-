#pragma once
#include <vector>

#include <sensor_msgs/msg/imu.hpp>

#include "ros2_universal_serial/codec/codec_base.hpp"
#include "ros2_universal_serial/data/imu_data.hpp"

namespace serial_driver
{
// ImuData <-> sensor_msgs/Imu
// 布局: [ax][ay][az][gx][gy][gz] 各 float32 小端，24 字节
class ImuCodec : public TypedCodec<sensor_msgs::msg::Imu>
{
public:
  const char * name() const override {return "ImuCodec";}

protected:
  std::vector<uint8_t> pack(const sensor_msgs::msg::Imu & m) override;
  bool unpack(const std::vector<uint8_t> & p, sensor_msgs::msg::Imu & m) override;
};
}
