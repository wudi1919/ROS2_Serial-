#pragma once
#include <cstdint>
#include <map>

namespace usart_protocol
{
// 序列号检测器
//
// 一个开关管收发两端：
//   enabled = false  -> check() 永远返回 kOk，不做任何检查，也不记账
//   enabled = true   -> 按 ID 记录上一帧 SEQ，检测丢帧 / 重复 / 乱序
//
// SEQ 是 8 位循环，判断规则：
//   seq == last + 1          正常
//   seq == last              重复
//   (seq - last) 在 2..127   丢帧（中间少了 n-1 帧）
//   (seq - last) >= 128      SEQ 回退（乱序）
class SeqTracker
{
public:
  enum class Status : uint8_t
  {
    kOk = 0,
    kDuplicate = 1,
    kGap = 2,
    kOutOfOrder = 3,
  };

  void set_enabled(bool enabled) {enabled_ = enabled;}
  bool enabled() const {return enabled_;}

  void reset()
  {
    last_.clear();
    gaps_ = duplicates_ = out_of_order_ = 0;
  }

  // 收到 / 发出的一个 SEQ，返回判定结果
  Status check(uint8_t id, uint8_t seq)
  {
    if (!enabled_) {return Status::kOk;}

    auto it = last_.find(id);
    if (it == last_.end()) {          // 该 ID 的第一帧
      last_[id] = seq;
      return Status::kOk;
    }

    const uint8_t delta = static_cast<uint8_t>(seq - it->second);
    if (delta == 0) {
      ++duplicates_;
      return Status::kDuplicate;
    }
    if (delta < 0x80) {
      if (delta > 1) {++gaps_;}       // 中间跳过了几帧
      it->second = seq;
      return (delta > 1) ? Status::kGap : Status::kOk;
    }

    ++out_of_order_;
    it->second = seq;
    return Status::kOutOfOrder;
  }

  uint64_t gaps() const {return gaps_;}
  uint64_t duplicates() const {return duplicates_;}
  uint64_t out_of_order() const {return out_of_order_;}

private:
  bool enabled_{false};
  std::map<uint8_t, uint8_t> last_;
  uint64_t gaps_{0};
  uint64_t duplicates_{0};
  uint64_t out_of_order_{0};
};
}
