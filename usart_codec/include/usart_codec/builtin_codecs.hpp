#pragma once
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "usart_codec/codec_base.hpp"

namespace usart_codec
{
// Twist: 3 × float32 小端，12 字节
class TwistCodec : public TypedCodec<geometry_msgs::msg::Twist>
{
public:
  const char * name() const override {return "TwistCodec";}

protected:
  std::vector<uint8_t> pack(const geometry_msgs::msg::Twist & m) override;
  bool unpack(const std::vector<uint8_t> & p, geometry_msgs::msg::Twist & m) override;
};

// 强制链接本翻译单元：静态库里的自注册只有被引用才会生效
void ensure_builtin_registered();

// 字节透传
class BytesCodec : public TypedCodec<std_msgs::msg::UInt8MultiArray>
{
public:
  const char * name() const override {return "BytesCodec";}

protected:
  std::vector<uint8_t> pack(const std_msgs::msg::UInt8MultiArray & m) override;
  bool unpack(const std::vector<uint8_t> & p, std_msgs::msg::UInt8MultiArray & m) override;
};
}
