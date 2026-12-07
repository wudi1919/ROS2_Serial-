// =============================================================================
// serial_node.cpp  ——  通用串口通讯节点（收发各独立线程）
//
// 数据流：
//   发送线程：/message_Tx 订阅 → 队列 → 独立 TX 线程 → 组帧 → 写串口
//   接收线程：串口 → ASIO 回调线程 → 拆帧 → 发布 /message_Rx
//
// 线上帧格式（不含 length 字节）：
//   [head1][head2][payload...][crc]
//     crc 长度由 crc_type 决定：0 无，1 CRC8（1字节），2 CRC16（2字节，低字节在前）
//     CRC 覆盖范围 = head1 + head2 + payload
//
// length 字段（在话题里，不在帧里）是权威值：
//   发送：帧里写 length 个数据字节，CRC 也只算这 length 个字节
//   接收：优先用参数 payload_length；未配置时沿用最近一次发送的 length
// （不要试图用 CRC 反推帧长：CRC8 有约 1/256 概率误判，实测会把长帧截成短帧）
//
// CRC 算法（和 MCU 对接按这个实现）：
//   CRC8 : 多项式 0x07，初值 0x00，不反转（CRC-8/ATM）
//   CRC16: 多项式 0xA001（反射），初值 0xFFFF（CRC-16/MODBUS），输出低字节在前
// =============================================================================

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cerrno>
#include <deque>
#include <system_error>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "io_context/io_context.hpp"
#include "serial_driver/serial_driver.hpp"

#include "ros2_universal_serial/msg/message_rx.hpp"
#include "ros2_universal_serial/msg/message_tx.hpp"

using MessageTx = ros2_universal_serial::msg::MessageTx;
using MessageRx = ros2_universal_serial::msg::MessageRx;

namespace
{
constexpr uint8_t kCrcNone = 0;
constexpr uint8_t kCrc8 = 1;
constexpr uint8_t kCrc16 = 2;

constexpr size_t kMaxPayload = 255;   // 单帧最大数据长度

// 发送队列满时的策略
enum class DropPolicy
{
  kDropOldest,   // 丢最旧的，保新（默认，适合控制指令）
  kBlock,        // 阻塞回调等空位，不丢帧（适合数据采集）
  kError,        // 丢弃并报错（适合暴露问题）
};

size_t crc_len_of(uint8_t crc_type)
{
  if (crc_type == kCrc8) {return 1;}
  if (crc_type == kCrc16) {return 2;}
  return 0;
}

// CRC-8/ATM：poly 0x07, init 0x00, 不反转
uint8_t crc8_atm(const uint8_t * data, size_t n)
{
  uint8_t crc = 0x00;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                         : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

// CRC-16/MODBUS：poly 0xA001(反射), init 0xFFFF
uint16_t crc16_modbus(const uint8_t * data, size_t n)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001)
                      : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}
}  // namespace

class SerialNode : public rclcpp::Node
{
public:
  SerialNode()
  : rclcpp::Node("serial_node"),
    ctx_(2),                 // ASIO 线程池：接收回调跑在这里
    drv_(ctx_)
  {
    // ------------------------- 参数 -------------------------
    port_name_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    baud_ = declare_parameter<int>("baudrate", 115200);
    const auto parity_str = declare_parameter<std::string>("parity", "none");
    const auto stop_bits_i = declare_parameter<int>("stop_bits", 1);
    const auto flow_str = declare_parameter<std::string>("flow_control", "none");
    reconnect_interval_ = declare_parameter<double>("reconnect_interval", 2.0);
    max_queue_ = static_cast<size_t>(declare_parameter<int>("tx_queue_size", 200));
    tx_qos_depth_ = static_cast<size_t>(declare_parameter<int>("tx_qos_depth", 32));

    const auto policy = declare_parameter<std::string>("drop_policy", "drop_oldest");
    if (policy == "block") {
      drop_policy_ = DropPolicy::kBlock;
    } else if (policy == "error") {
      drop_policy_ = DropPolicy::kError;
    } else {
      drop_policy_ = DropPolicy::kDropOldest;
    }

    // 接收侧解析配置
    rx_head1_ = static_cast<uint8_t>(declare_parameter<int>("frame_head1", 0xAB));
    rx_head2_ = static_cast<uint8_t>(declare_parameter<int>("frame_head2", 0xBA));

    // 可选：多组帧头，扁平数组 [h1,h2, h1,h2, ...]
    // 不配则只用 frame_head1/frame_head2 这一对
    const auto extra = declare_parameter<std::vector<int64_t>>("rx_headers", std::vector<int64_t>{});
    rx_heads_.clear();
    if (extra.size() >= 2 && extra.size() % 2 == 0) {
      for (size_t i = 0; i + 1 < extra.size(); i += 2) {
        rx_heads_.emplace_back(
          static_cast<uint8_t>(extra[i]), static_cast<uint8_t>(extra[i + 1]));
      }
    }
    if (rx_heads_.empty()) {
      rx_heads_.emplace_back(rx_head1_, rx_head2_);
    }
    rx_crc_type_ = static_cast<uint8_t>(declare_parameter<int>("crc_type", 0));
    rx_payload_len_ = declare_parameter<int>("payload_length", 0);

    if (rx_crc_type_ > kCrc16) {
      RCLCPP_WARN(get_logger(), "crc_type=%d 不支持，按 0 处理", rx_crc_type_);
      rx_crc_type_ = kCrcNone;
    }
    if (rx_payload_len_ < 0) {
      rx_payload_len_ = 0;
    }

    // 定帧能力检查：帧里没有 length 字节，接收端必须知道每帧多长
    if (rx_payload_len_ <= 0) {
      RCLCPP_WARN(
        get_logger(),
        "未设置 payload_length，接收侧将沿用最近一次 /message_Tx 的 length；"
        "若从未发过消息则收不到任何帧（建议直接配 payload_length）");
    }

    // ------------------------- 串口配置 -------------------------
    drivers::serial_driver::SerialPortConfig cfg(
      static_cast<uint32_t>(baud_),
      to_flow_control(flow_str),
      to_parity(parity_str),
      to_stop_bits(stop_bits_i));
    drv_.init_port(port_name_, cfg);

    // ------------------------- 话题 -------------------------
    rx_pub_ = create_publisher<MessageRx>("message_Rx", 100);

    // 发送订阅单独放一个回调组：block 策略下阻塞它，不影响定时器和服务
    tx_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions tx_opts;
    tx_opts.callback_group = tx_cb_group_;

    rclcpp::QoS tx_qos{rclcpp::KeepLast(tx_qos_depth_)};
    tx_qos.reliable();                       // 可靠传输，避免 DDS 层静默丢

    tx_sub_ = create_subscription<MessageTx>(
      "message_Tx", tx_qos,
      [this](MessageTx::SharedPtr msg) {enqueue_tx(*msg);},
      tx_opts);

    // ------------------------- 启动发送线程 -------------------------
    running_.store(true);
    tx_thread_ = std::thread([this]() {tx_loop();});

    // ------------------------- 首次打开 + 看门狗 -------------------------
    last_attempt_ = std::chrono::steady_clock::now() -
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(reconnect_interval_));
    try_open();

    watchdog_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() {try_open();});

    // 每 5 秒报一次发送/丢弃统计（只在有丢弃时打印，避免刷屏）
    stats_timer_ = create_wall_timer(
      std::chrono::seconds(5), [this]() {
        const size_t d = dropped_;
        if (d != last_reported_dropped_) {
          RCLCPP_WARN(
            get_logger(), "发送统计: 累计丢弃 %zu 帧（队列上限 %zu，保新弃旧）",
            d, max_queue_);
          last_reported_dropped_ = d;
        }
      });

    RCLCPP_INFO_STREAM(
      get_logger(),
      "serial_node 启动: port=" << port_name_
        << " " << baud_ << " 8" << parity_str << stop_bits_i
        << " | 接收: 帧头组数=" << rx_heads_.size() << " 首组="
        << std::hex << std::uppercase
        << static_cast<int>(rx_head1_) << " " << static_cast<int>(rx_head2_)
        << std::dec << " crc=" << static_cast<int>(rx_crc_type_)
        << " payload_length=" << rx_payload_len_
        << " | 发送队列=" << max_queue_
        << " QoS深度=" << tx_qos_depth_
        << " 策略=" << policy);
  }

  ~SerialNode() override
  {
    running_.store(false);
    cv_.notify_all();
    space_cv_.notify_all();
    if (tx_thread_.joinable()) {
      tx_thread_.join();
    }
    if (drv_.port()) {
      drv_.port()->close();
    }
  }

private:
  // =========================================================================
  // 发送侧
  // =========================================================================
  static drivers::serial_driver::FlowControl to_flow_control(const std::string & s)
  {
    using drivers::serial_driver::FlowControl;
    if (s == "hardware") {return FlowControl::HARDWARE;}
    if (s == "software") {return FlowControl::SOFTWARE;}
    return FlowControl::NONE;
  }

  static drivers::serial_driver::Parity to_parity(const std::string & s)
  {
    using drivers::serial_driver::Parity;
    if (s == "odd") {return Parity::ODD;}
    if (s == "even") {return Parity::EVEN;}
    return Parity::NONE;
  }

  static drivers::serial_driver::StopBits to_stop_bits(int v)
  {
    using drivers::serial_driver::StopBits;
    if (v == 2) {return StopBits::TWO;}
    if (v == 15) {return StopBits::ONE_POINT_FIVE;}
    return StopBits::ONE;
  }

  // 订阅回调（executor 线程）只入队
  void enqueue_tx(const MessageTx & msg)
  {
    {
      std::unique_lock<std::mutex> lk(mtx_);

      if (drop_policy_ == DropPolicy::kBlock) {
        // 阻塞等空位：不丢帧，把背压一路传回发布者
        space_cv_.wait(
          lk, [this]() {return tx_queue_.size() < max_queue_ || !running_.load();});
        if (!running_.load()) {
          return;                                  // 节点正在退出
        }
      } else if (tx_queue_.size() >= max_queue_) {
        if (drop_policy_ == DropPolicy::kError) {
          const size_t n = ++rejected_;
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "发送队列已满(%zu)，丢弃本帧，累计拒绝 %zu 帧",
            max_queue_, n);
          return;                                  // 丢新的
        }
        tx_queue_.pop_front();                     // kDropOldest：丢最旧的
        const size_t n = ++dropped_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "发送队列已满(%zu)，丢弃最旧一帧，累计丢弃 %zu 帧",
          max_queue_, n);
      }

      tx_queue_.push_back(msg);
    }
    cv_.notify_one();              // 唤醒发送线程
  }

  // 发送线程主循环
  void tx_loop()
  {
    while (running_.load()) {
      MessageTx msg;
      {
        std::unique_lock<std::mutex> lk(mtx_);
        cv_.wait(lk, [this]() {return !tx_queue_.empty() || !running_.load();});
        if (!running_.load()) {
          break;
        }
        msg = std::move(tx_queue_.front());
        tx_queue_.pop_front();
      }
      space_cv_.notify_one();      // 告诉阻塞中的回调：有空位了
      write_frame(msg);
    }
  }

  // 组帧 + 写串口（只在发送线程里执行）
  // 帧格式：head1 head2 payload... crc
  void write_frame(const MessageTx & msg)
  {
    if (!drv_.port()->is_open()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "串口未打开，丢弃本次发送");
      return;
    }

    // ---------------------------------------------------------------
    // length 是权威字段：帧里写多少字节、CRC 算多少字节，全看它
    // （length 本身不写进串口帧）
    // ---------------------------------------------------------------
    const size_t len = static_cast<size_t>(msg.length);

    if (len > kMaxPayload) {
      RCLCPP_ERROR(
        get_logger(), "length=%zu 超过上限 %zu，丢弃本帧", len, kMaxPayload);
      return;
    }
    if (msg.payload.size() < len) {
      RCLCPP_ERROR(
        get_logger(),
        "length=%zu 但 payload 只有 %zu 字节，无法发送，丢弃本帧",
        len, msg.payload.size());
      return;
    }
    if (msg.payload.size() > len) {
      RCLCPP_WARN(
        get_logger(),
        "payload 有 %zu 字节，按 length=%zu 只发前 %zu 字节",
        msg.payload.size(), len, len);
    }

    std::vector<uint8_t> frame;
    frame.reserve(len + 2 + 2);
    frame.push_back(msg.head1);
    frame.push_back(msg.head2);
    frame.insert(
      frame.end(), msg.payload.begin(), msg.payload.begin() + static_cast<long>(len));


    // CRC 覆盖 head1 + head2 + payload
    if (msg.crc_type == kCrc8) {
      frame.push_back(crc8_atm(frame.data(), frame.size()));
    } else if (msg.crc_type == kCrc16) {
      const uint16_t c = crc16_modbus(frame.data(), frame.size());
      frame.push_back(static_cast<uint8_t>(c & 0xFF));          // 低字节在前
      frame.push_back(static_cast<uint8_t>((c >> 8) & 0xFF));
    }

    // 循环补齐：底层 send() 是 write_some，可能只写一部分
    size_t off = 0;
    while (off < frame.size()) {
      std::vector<uint8_t> chunk(
        frame.begin() + static_cast<long>(off), frame.end());
      size_t n = 0;
      try {
        n = drv_.port()->send(chunk);
      } catch (const std::system_error & e) {
        // 下游缓冲满（EAGAIN/EWOULDBLOCK）：不是错误，退让后重试同一段数据。
        // 之前这里直接 close，慢速接收方会把链路写断。
        const int ev = e.code().value();
        if (ev == EAGAIN || ev == EWOULDBLOCK) {
          ++would_block_;
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          continue;                // 不推进 off，重试本段
        }
        RCLCPP_ERROR(get_logger(), "串口写入异常: %s", e.what());
        drv_.port()->close();
        return;
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "串口写入异常: %s", e.what());
        drv_.port()->close();
        return;
      }
      if (n == 0) {
        RCLCPP_ERROR(get_logger(), "串口写入 0 字节，放弃本帧");
        return;
      }
      off += n;
    }

    last_tx_len_.store(static_cast<int>(len));   // 供接收侧参考

    RCLCPP_INFO(
      get_logger(), "TX %zu 字节 (length=%zu, crc_type=%u)",
      frame.size(), len, msg.crc_type);
  }

  // =========================================================================
  // 接收侧（跑在 ASIO 线程）
  // =========================================================================
  void try_open()
  {
    if (drv_.port()->is_open()) {
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
      std::chrono::duration<double>(now - last_attempt_).count();
    if (elapsed < reconnect_interval_) {
      return;
    }
    last_attempt_ = now;

    try {
      drv_.port()->open();
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "打开串口 %s 失败: %s（每 %.1f 秒重试）",
        port_name_.c_str(), e.what(), reconnect_interval_);
      return;
    }

    RCLCPP_INFO(get_logger(), "串口已打开: %s @ %d", port_name_.c_str(), baud_);
    rx_buf_.clear();
    drv_.port()->async_receive(
      [this](std::vector<uint8_t> & buf, const size_t & n) {on_rx(buf, n);});
  }

  void on_rx(std::vector<uint8_t> & buf, const size_t & n)
  {
    if (n == 0) {
      return;
    }
    rx_buf_.insert(rx_buf_.end(), buf.begin(), buf.begin() + static_cast<long>(n));
    parse_frames();
  }

  // 校验 rx_buf_ 中从 i 开始、payload 长度 len 的这一帧的 CRC
  bool crc_ok(size_t i, size_t len) const
  {
    const uint8_t * p = &rx_buf_[i];
    if (rx_crc_type_ == kCrc8) {
      return crc8_atm(p, 2 + len) == rx_buf_[i + 2 + len];
    }
    if (rx_crc_type_ == kCrc16) {
      const uint16_t want = crc16_modbus(p, 2 + len);
      const uint16_t got =
        static_cast<uint16_t>(rx_buf_[i + 2 + len]) |
        (static_cast<uint16_t>(rx_buf_[i + 3 + len]) << 8);
      return want == got;
    }
    return true;   // 不校验
  }

  void publish_frame(size_t i, size_t len)
  {
    MessageRx out;
    out.head1 = rx_buf_[i];
    out.head2 = rx_buf_[i + 1];
    out.length = static_cast<uint8_t>(len);
    out.payload.assign(
      rx_buf_.begin() + static_cast<long>(i) + 2,
      rx_buf_.begin() + static_cast<long>(i) + 2 + len);
    rx_pub_->publish(out);
  }

  // 拆帧：head1 head2 payload... crc（无 length 字节）
  void parse_frames()
  {
    const size_t crc_len = crc_len_of(rx_crc_type_);
    size_t i = 0;

    while (i + 2 + crc_len <= rx_buf_.size()) {
      // 1. 找帧头（支持多组）
      bool head_ok = false;
      for (const auto & h : rx_heads_) {
        if (rx_buf_[i] == h.first && rx_buf_[i + 1] == h.second) {
          head_ok = true;
          break;
        }
      }
      if (!head_ok) {
        ++i;
        continue;
      }

      // 有效长度：优先用参数 payload_length，否则沿用最近一次发送用的 length
      const int eff_len =
        (rx_payload_len_ > 0) ? rx_payload_len_ : last_tx_len_.load();

      if (eff_len <= 0) {
        break;                                    // 还不知道多长，定不了帧
      }

      const size_t len = static_cast<size_t>(eff_len);
      const size_t need = 2 + len + crc_len;
      if (i + need > rx_buf_.size()) {
        break;                                    // 没收全，等下一批
      }
      if (crc_len > 0 && !crc_ok(i, len)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "CRC 校验失败（length=%zu），重同步", len);
        ++i;                                      // 校验失败，滑一字节
        continue;
      }
      publish_frame(i, len);
      i += need;
    }

    rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + static_cast<long>(i));
  }

  // =========================================================================
  // 成员
  // =========================================================================
  drivers::common::IoContext ctx_;
  drivers::serial_driver::SerialDriver drv_;

  rclcpp::Publisher<MessageRx>::SharedPtr rx_pub_;
  rclcpp::Subscription<MessageTx>::SharedPtr tx_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
  size_t last_reported_dropped_{0};

  // 发送线程
  std::thread tx_thread_;
  std::atomic<bool> running_{false};
  std::mutex mtx_;
  std::condition_variable cv_;        // 通知发送线程：有数据了
  std::condition_variable space_cv_;  // 通知阻塞的回调：有空位了
  std::deque<MessageTx> tx_queue_;
  size_t max_queue_{200};
  size_t tx_qos_depth_{32};
  DropPolicy drop_policy_{DropPolicy::kDropOldest};
  rclcpp::CallbackGroup::SharedPtr tx_cb_group_;
  std::atomic<size_t> dropped_{0};     // kDropOldest 丢弃数
  std::atomic<size_t> rejected_{0};    // kError 拒绝数
  std::atomic<size_t> would_block_{0}; // 写入 EAGAIN 次数（下游慢）

  // 接收
  std::vector<uint8_t> rx_buf_;
  uint8_t rx_head1_{0xAB};
  uint8_t rx_head2_{0xBA};
  std::vector<std::pair<uint8_t, uint8_t>> rx_heads_;   // 支持的帧头集合
  uint8_t rx_crc_type_{0};
  int rx_payload_len_{0};
  std::atomic<int> last_tx_len_{0};   // 最近一次发送用的 length

  std::string port_name_;
  int baud_{115200};
  double reconnect_interval_{2.0};
  std::chrono::steady_clock::time_point last_attempt_{};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<SerialNode>();

  // 多线程执行器：block 策略会把 TX 订阅的回调阻塞住，
  // 用 3 个线程保证定时器 / 参数服务仍有线程可用。
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
