// =============================================================================
// test_codec.cpp —— Codec 编解码单元测试
//
// 重点验证字节布局（偏移、长度、字节序），这是两端最容易对错的地方。
// =============================================================================
#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "usart_codec/builtin_codecs.hpp"
#include "usart_codec/codec_base.hpp"
#include "usart_codec/codec_registry.hpp"

using geometry_msgs::msg::Twist;
using std_msgs::msg::UInt8MultiArray;

TEST(Codec, TwistLayoutIsTwelveBytesLittleEndian)
{
  usart_codec::TwistCodec codec;
  Twist m;
  m.linear.x = 0.5;
  m.linear.y = -0.2;
  m.angular.z = 1.0;

  auto payload = codec.encode(std::make_shared<const Twist>(m));

  ASSERT_EQ(payload.size(), 12u);
  // 0.5f = 00 00 00 3F（小端）
  EXPECT_EQ(payload[0], 0x00);
  EXPECT_EQ(payload[1], 0x00);
  EXPECT_EQ(payload[2], 0x00);
  EXPECT_EQ(payload[3], 0x3F);
  // -0.2f = CD CC 4C BE
  EXPECT_EQ(payload[4], 0xCD);
  EXPECT_EQ(payload[5], 0xCC);
  EXPECT_EQ(payload[6], 0x4C);
  EXPECT_EQ(payload[7], 0xBE);
  // 1.0f = 00 00 80 3F
  EXPECT_EQ(payload[8], 0x00);
  EXPECT_EQ(payload[9], 0x00);
  EXPECT_EQ(payload[10], 0x80);
  EXPECT_EQ(payload[11], 0x3F);
}

TEST(Codec, TwistRoundTrip)
{
  usart_codec::TwistCodec codec;
  Twist in;
  in.linear.x = 0.5;
  in.linear.y = -0.2;
  in.angular.z = 1.0;

  auto payload = codec.encode(std::make_shared<const Twist>(in));
  auto out = codec.decode(payload);

  ASSERT_NE(out, nullptr);
  auto m = std::static_pointer_cast<Twist>(out);
  EXPECT_FLOAT_EQ(m->linear.x, 0.5);
  EXPECT_FLOAT_EQ(m->linear.y, -0.2);
  EXPECT_FLOAT_EQ(m->angular.z, 1.0);
}

TEST(Codec, TwistRejectsWrongLength)
{
  usart_codec::TwistCodec codec;
  EXPECT_EQ(codec.decode(std::vector<uint8_t>(11, 0)), nullptr);
  EXPECT_EQ(codec.decode(std::vector<uint8_t>(13, 0)), nullptr);
  EXPECT_EQ(codec.decode(std::vector<uint8_t>(0)), nullptr);
}

TEST(Codec, BytesCodecPassThrough)
{
  usart_codec::BytesCodec codec;
  UInt8MultiArray in;
  in.data = {0x11, 0x22, 0x33};

  auto payload = codec.encode(std::make_shared<const UInt8MultiArray>(in));
  EXPECT_EQ(payload, in.data);

  auto out = codec.decode(payload);
  ASSERT_NE(out, nullptr);
  auto m = std::static_pointer_cast<UInt8MultiArray>(out);
  EXPECT_EQ(m->data, in.data);
}

TEST(Codec, BytesCodecAllowsEmpty)
{
  usart_codec::BytesCodec codec;
  UInt8MultiArray in;
  auto payload = codec.encode(std::make_shared<const UInt8MultiArray>(in));
  EXPECT_TRUE(payload.empty());
  auto out = codec.decode(payload);
  ASSERT_NE(out, nullptr);
}

TEST(Registry, BuiltinCodecsRegistered)
{
  usart_codec::ensure_builtin_registered();
  auto & reg = usart_codec::CodecRegistry::instance();
  EXPECT_TRUE(reg.has("TwistCodec"));
  EXPECT_TRUE(reg.has("BytesCodec"));
  EXPECT_FALSE(reg.has("NoSuchCodec"));
  EXPECT_NE(reg.create("TwistCodec"), nullptr);
  EXPECT_EQ(reg.create("NoSuchCodec"), nullptr);
  EXPECT_NE(reg.create("TwistCodec")->name(), nullptr);
}
