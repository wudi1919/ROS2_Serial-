#pragma once
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>

#include "ros2_universal_serial/protocol/frame.hpp"

namespace serial_driver
{
// 接收队列：RX 线程写入，ROS 侧取出
class RxBuffer
{
public:
  explicit RxBuffer(size_t capacity) : capacity_(capacity) {}

  void push(const Frame & f)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (queue_.size() >= capacity_) {
      queue_.pop_front();
      ++dropped_;
    }
    queue_.push_back(f);
    cv_.notify_one();
  }

  // 非阻塞取出
  bool pop(Frame & out)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (queue_.empty()) {return false;}
    out = std::move(queue_.front());
    queue_.pop_front();
    return true;
  }

  size_t depth() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return queue_.size();
  }

  uint64_t dropped() const {return dropped_;}

  void wake() {cv_.notify_all();}

private:
  size_t capacity_;
  mutable std::mutex mtx_;
  std::condition_variable cv_;
  std::deque<Frame> queue_;
  uint64_t dropped_{0};
};
}
