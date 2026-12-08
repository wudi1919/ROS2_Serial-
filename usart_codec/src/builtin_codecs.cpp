#include "usart_codec/builtin_codecs.hpp"

#include "usart_codec/codec_registry.hpp"

namespace usart_codec
{

std::vector<uint8_t> TwistCodec::pack(const geometry_msgs::msg::Twist & m)
{
  std::vector<uint8_t> out;
  out.reserve(12);
  put_f32_le(out, static_cast<float>(m.linear.x));
  put_f32_le(out, static_cast<float>(m.linear.y));
  put_f32_le(out, static_cast<float>(m.angular.z));
  return out;
}

bool TwistCodec::unpack(const std::vector<uint8_t> & p, geometry_msgs::msg::Twist & m)
{
  if (p.size() != 12) {return false;}
  m.linear.x = get_f32_le(p, 0);
  m.linear.y = get_f32_le(p, 4);
  m.angular.z = get_f32_le(p, 8);
  return true;
}

std::vector<uint8_t> BytesCodec::pack(const std_msgs::msg::UInt8MultiArray & m)
{
  return m.data;
}

bool BytesCodec::unpack(
  const std::vector<uint8_t> & p, std_msgs::msg::UInt8MultiArray & m)
{
  m.data = p;
  return true;
}

namespace
{
const bool g_reg_twist =
  (CodecRegistry::instance().add(
    "TwistCodec", [] {return std::make_shared<TwistCodec>();}), true);
const bool g_reg_bytes =
  (CodecRegistry::instance().add(
    "BytesCodec", [] {return std::make_shared<BytesCodec>();}), true);
}

void ensure_builtin_registered()
{
  (void)g_reg_twist;
  (void)g_reg_bytes;
}
}
