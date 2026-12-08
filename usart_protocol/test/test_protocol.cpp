// =============================================================================
// test_protocol.cpp —— 组帧 / 拆帧单元测试
//
// 不依赖 ROS、串口、硬件，纯字节级。
// =============================================================================
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "usart_protocol/protocol_manager.hpp"

namespace
{
usart_protocol::ProtocolConfig make_cfg(
  usart_crc::Type crc = usart_crc::Type::kCrc8Atm,
  usart_protocol::CrcRange range = usart_protocol::CrcRange::kAll)
{
  usart_protocol::ProtocolConfig cfg;
  cfg.sof = 0xAA;
  cfg.version = 0x01;
  cfg.crc_type = crc;
  cfg.crc_range = range;
  cfg.max_payload = 250;
  return cfg;
}

usart_protocol::Frame make_frame(uint8_t id = 0x41, size_t n = 4)
{
  usart_protocol::Frame f;
  f.id = id;
  f.seq = 0x07;
  for (size_t i = 0; i < n; ++i) {f.payload.push_back(static_cast<uint8_t>(i + 1));}
  return f;
}
}  // namespace

TEST(Protocol, BuildThenParseRoundTrip)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  auto f = make_frame();
  auto bytes = pm.build(f);

  ASSERT_EQ(bytes.size(), usart_protocol::kHeaderSize + 4 + 1);
  EXPECT_EQ(bytes[0], 0xAA);
  EXPECT_EQ(bytes[1], 0x01);
  EXPECT_EQ(bytes[2], 0x41);
  EXPECT_EQ(bytes[3], 0x07);
  EXPECT_EQ(bytes[4], 4);

  auto r = pm.feed(bytes.data(), bytes.size());
  ASSERT_EQ(r.frames.size(), 1u);
  EXPECT_EQ(r.frames[0].id, 0x41);
  EXPECT_EQ(r.frames[0].seq, 0x07);
  EXPECT_EQ(r.frames[0].payload, f.payload);
  EXPECT_EQ(r.crc_errors, 0u);
}

TEST(Protocol, StickyTwoFramesInOneChunk)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  auto a = pm.build(make_frame(0x41, 2));
  auto b = pm.build(make_frame(0x42, 6));

  std::vector<uint8_t> both = a;
  both.insert(both.end(), b.begin(), b.end());

  auto r = pm.feed(both.data(), both.size());
  ASSERT_EQ(r.frames.size(), 2u);
  EXPECT_EQ(r.frames[0].id, 0x41);
  EXPECT_EQ(r.frames[1].id, 0x42);
  EXPECT_EQ(r.frames[1].payload.size(), 6u);
}

TEST(Protocol, HalfFrameWaitsForRest)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  auto bytes = pm.build(make_frame(0x41, 8));

  auto r1 = pm.feed(bytes.data(), 6);
  EXPECT_EQ(r1.frames.size(), 0u);          // 半包，不出帧
  EXPECT_EQ(r1.crc_errors, 0u);             // 也不算错

  auto r2 = pm.feed(bytes.data() + 6, bytes.size() - 6);
  ASSERT_EQ(r2.frames.size(), 1u);
}

TEST(Protocol, ByteByByteFeed)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  auto bytes = pm.build(make_frame(0x43, 5));

  size_t got = 0;
  for (size_t i = 0; i < bytes.size(); ++i) {
    auto r = pm.feed(&bytes[i], 1);
    got += r.frames.size();
  }
  EXPECT_EQ(got, 1u);
}

TEST(Protocol, GarbageBeforeFrameResyncs)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  auto bytes = pm.build(make_frame(0x41, 4));

  std::vector<uint8_t> junk = {0x00, 0xFF, 0x12, 0x34};
  junk.insert(junk.end(), bytes.begin(), bytes.end());

  auto r = pm.feed(junk.data(), junk.size());
  ASSERT_EQ(r.frames.size(), 1u);
  EXPECT_EQ(r.resync_bytes, 4u);
}

TEST(Protocol, CrcErrorSkipsAndRecovers)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  auto bad = pm.build(make_frame(0x41, 4));
  bad.back() ^= 0xFF;                        // 破坏 CRC
  auto good = pm.build(make_frame(0x42, 4));

  std::vector<uint8_t> all = bad;
  all.insert(all.end(), good.begin(), good.end());

  auto r = pm.feed(all.data(), all.size());
  EXPECT_EQ(r.crc_errors, 1u);
  ASSERT_EQ(r.frames.size(), 1u);
  EXPECT_EQ(r.frames[0].id, 0x42);          // 坏帧被跳过，好帧仍解析
}

TEST(Protocol, VersionMismatchRejected)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  auto bytes = pm.build(make_frame());
  bytes[1] = 0x02;                           // 改版本

  auto r = pm.feed(bytes.data(), bytes.size());
  EXPECT_EQ(r.frames.size(), 0u);
  EXPECT_GT(r.version_errors, 0u);
}

TEST(Protocol, OversizeLengthCountsLenError)
{
  usart_protocol::ProtocolConfig cfg = make_cfg();
  cfg.max_payload = 16;
  usart_protocol::ProtocolManager pm(cfg);

  auto bytes = pm.build(make_frame(0x41, 4));
  bytes[4] = 200;                            // LEN 超过 max_payload

  auto r = pm.feed(bytes.data(), bytes.size());
  EXPECT_EQ(r.frames.size(), 0u);
  EXPECT_GT(r.len_errors, 0u);
}

TEST(Protocol, AllCrcTypesRoundTrip)
{
  for (auto t : {usart_crc::Type::kNone, usart_crc::Type::kCrc8Atm,
      usart_crc::Type::kCrc16Modbus, usart_crc::Type::kCrc8Dallas})
  {
    usart_protocol::ProtocolManager pm(make_cfg(t));
    auto f = make_frame(0x45, 7);
    auto bytes = pm.build(f);
    auto r = pm.feed(bytes.data(), bytes.size());
    ASSERT_EQ(r.frames.size(), 1u) << usart_crc::to_string(t);
    EXPECT_EQ(r.frames[0].payload, f.payload);
  }
}

TEST(Protocol, PayloadOnlyRangeRoundTrip)
{
  usart_protocol::ProtocolManager pm(
    make_cfg(usart_crc::Type::kCrc8Atm, usart_protocol::CrcRange::kPayload));
  auto f = make_frame(0x46, 9);
  auto bytes = pm.build(f);
  auto r = pm.feed(bytes.data(), bytes.size());
  ASSERT_EQ(r.frames.size(), 1u);

  // 改帧头不影响 payload-only 的 CRC 校验
  usart_protocol::ProtocolManager pm2(
    make_cfg(usart_crc::Type::kCrc8Atm, usart_protocol::CrcRange::kPayload));
  bytes[3] ^= 0xFF;                          // 改 seq（不在 CRC 范围内）
  auto r2 = pm2.feed(bytes.data(), bytes.size());
  // seq 变了但 payload 没变，CRC 仍应通过（除非实现把 seq 算进去了）
  EXPECT_EQ(r2.crc_errors, 0u);
}

TEST(Protocol, EmptyPayloadRoundTrip)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  usart_protocol::Frame f;
  f.id = 0x47;
  f.seq = 1;
  auto bytes = pm.build(f);
  EXPECT_EQ(bytes[4], 0);                    // LEN = 0

  auto r = pm.feed(bytes.data(), bytes.size());
  ASSERT_EQ(r.frames.size(), 1u);
  EXPECT_TRUE(r.frames[0].payload.empty());
}

TEST(Protocol, ResetDropsBufferedBytes)
{
  usart_protocol::ProtocolManager pm(make_cfg());
  auto bytes = pm.build(make_frame(0x41, 4));
  pm.feed(bytes.data(), 3);                  // 留半包
  pm.reset();
  auto r = pm.feed(bytes.data() + 3, bytes.size() - 3);
  EXPECT_EQ(r.frames.size(), 0u);            // 前面的被丢弃，解析不出完整帧
}
