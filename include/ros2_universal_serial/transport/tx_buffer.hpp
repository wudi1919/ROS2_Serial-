#pragma once
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>

#include "ros2_universal_serial/protocol/frame.hpp"

namespace serial_driver
{
// 发送策略
enum class SendPolicy : uint8_t
{
  kFifo = 0,    // 保序，全部发送
  kLatest = 1,  // 同 ID 只保留最新
};

// 发送队列：多个话题共用，单线程消费
class TxBuffer
{
public:
  TxBuffer(size_t capacity, const std::map<uint8_t, SendPolicy> & policies)
  : capacity_(capacity), policies_(policies) {}

  // 返回 false 表示丢弃
  bool push(const Frame & f)
  {
    std::unique_lock<std::mutex> lk(mtx_);
    const SendPolicy pol = policy_of(f.id);

    if (pol == SendPolicy::kLatest) {
      auto it = latest_idx_.find(f.id);
      if (it != latest_idx_.end() && it->second < queue_.size()) {
        queue_[it->second] = f;      // 原地替换
        ++replaced_;
        cv_.notify_one();
        return true;
      }
    }

    if (queue_.size() >= capacity_) {
      ++dropped_;
      return false;
    }
    latest_idx_[f.id] = queue_.size();
    queue_.push_back(f);
    cv_.notify_one();
    return true;
  }

  // 阻塞取（可被 stop 唤醒）
  bool wait_pop(Frame & out, const std::atomic<bool> & running)
  {
    std::unique_lock<std::mutex> lk(mtx_);
    cv_.wait(lk, [this, &running]() {return !queue_.empty() || !running.load();});
    if (!running.load()) {return false;}
    out = std::move(queue_.front());
    queue_.pop_front();
    latest_idx_.clear();
    for (size_t i = 0; i < queue_.size(); ++i) {
      latest_idx_[queue_[i].id] = i;
    }
    return true;
  }

  void wake() {cv_.notify_all();}

  size_t depth() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return queue_.size();
  }

  uint64_t dropped() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return dropped_;
  }

  uint64_t replaced() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return replaced_;
  }

private:
  SendPolicy policy_of(uint8_t id) const
  {
    auto it = policies_.find(id);
    return (it == policies_.end()) ? SendPolicy::kFifo : it->second;
  }

  size_t capacity_;
  std::map<uint8_t, SendPolicy> policies_;
  mutable std::mutex mtx_;
  std::condition_variable cv_;
  std::deque<Frame> queue_;
  std::map<uint8_t, size_t> latest_idx_;
  uint64_t dropped_{0};
  uint64_t replaced_{0};
};
}
