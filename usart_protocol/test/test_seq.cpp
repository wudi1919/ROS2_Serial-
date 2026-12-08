#include <gtest/gtest.h>

#include "usart_protocol/seq_tracker.hpp"

using usart_protocol::SeqTracker;
using Status = usart_protocol::SeqTracker::Status;

TEST(Seq, DisabledNeverReports)
{
  SeqTracker t;                       // 默认关闭
  EXPECT_FALSE(t.enabled());
  // 随便乱来都不报错
  EXPECT_EQ(t.check(0x41, 0), Status::kOk);
  EXPECT_EQ(t.check(0x41, 99), Status::kOk);
  EXPECT_EQ(t.check(0x41, 99), Status::kOk);
  EXPECT_EQ(t.check(0x41, 0), Status::kOk);
  EXPECT_EQ(t.gaps(), 0u);
  EXPECT_EQ(t.duplicates(), 0u);
  EXPECT_EQ(t.out_of_order(), 0u);
}

TEST(Seq, EnabledFirstFrameIsOk)
{
  SeqTracker t;
  t.set_enabled(true);
  EXPECT_EQ(t.check(0x41, 7), Status::kOk);
  EXPECT_EQ(t.gaps(), 0u);
}

TEST(Seq, ConsecutiveIsOk)
{
  SeqTracker t;
  t.set_enabled(true);
  for (int i = 0; i < 10; ++i) {EXPECT_EQ(t.check(0x41, i), Status::kOk);}
  EXPECT_EQ(t.gaps(), 0u);
  EXPECT_EQ(t.duplicates(), 0u);
}

TEST(Seq, GapDetected)
{
  SeqTracker t;
  t.set_enabled(true);
  t.check(0x41, 0);
  EXPECT_EQ(t.check(0x41, 3), Status::kGap);      // 0 -> 3，丢 1、2
  EXPECT_EQ(t.gaps(), 1u);
  EXPECT_EQ(t.check(0x41, 4), Status::kOk);
}

TEST(Seq, DuplicateDetected)
{
  SeqTracker t;
  t.set_enabled(true);
  t.check(0x41, 5);
  EXPECT_EQ(t.check(0x41, 5), Status::kDuplicate);
  EXPECT_EQ(t.duplicates(), 1u);
}

TEST(Seq, OutOfOrderDetected)
{
  SeqTracker t;
  t.set_enabled(true);
  t.check(0x41, 10);
  EXPECT_EQ(t.check(0x41, 5), Status::kOutOfOrder);   // 回退
  EXPECT_EQ(t.out_of_order(), 1u);
}

TEST(Seq, WrapAroundIsOk)
{
  SeqTracker t;
  t.set_enabled(true);
  t.check(0x41, 254);
  EXPECT_EQ(t.check(0x41, 255), Status::kOk);
  EXPECT_EQ(t.check(0x41, 0), Status::kOk);           // 255 -> 0 正常回绕
  EXPECT_EQ(t.check(0x41, 1), Status::kOk);
  EXPECT_EQ(t.gaps(), 0u);
}

TEST(Seq, PerIdIndependent)
{
  SeqTracker t;
  t.set_enabled(true);
  t.check(0x41, 0);
  t.check(0x42, 0);
  EXPECT_EQ(t.check(0x41, 1), Status::kOk);           // 不同 ID 各自计数
  EXPECT_EQ(t.check(0x42, 1), Status::kOk);
  EXPECT_EQ(t.check(0x41, 5), Status::kGap);
  EXPECT_EQ(t.check(0x42, 2), Status::kOk);
  EXPECT_EQ(t.gaps(), 1u);
}

TEST(Seq, ResetClearsState)
{
  SeqTracker t;
  t.set_enabled(true);
  t.check(0x41, 0);
  t.check(0x41, 9);
  EXPECT_EQ(t.gaps(), 1u);
  t.reset();
  EXPECT_EQ(t.gaps(), 0u);
  EXPECT_EQ(t.check(0x41, 100), Status::kOk);         // 重置后首帧
}
