// =============================================================================
// serial_node.cpp  ——  串口层（只做帧 <-> 字节，不懂任何业务话题）
//
//   /message_tx  (MessageTx)  ──> 组帧 ──> 串口
//   /message_rx  (MessageRx)  <── 拆帧 <── 串口
//
// 帧信封、CRC、序列号、线程、队列、重连、统计都在这里。
// 业务话题的连接由 pack_node 负责。
//
// payload 长度自动：TX 用 MessageTx.payload 的实际长度；RX 若配置为变长
// （长度 0）则用帧里的 len 字节，否则用配置的定长。
// =============================================================================

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "io_context/io_context.hpp"
#include "serial_driver/serial_driver.hpp"

#include "ros2_universal_serial/msg/message_rx.hpp"
#include "ros2_universal_serial/msg/message_tx.hpp"
#include "ros2_universal_serial/msg/serial_status.hpp"
#include "ros2_universal_serial/usart.hpp"

using MessageTx = ros2_universal_serial::msg::MessageTx;
using MessageRx = ros2_universal_serial::msg::MessageRx;
using Status = ros2_universal_serial::msg::SerialStatus;

namespace
{
enum class DropPolicy {kDropOldest, kBlock, kError};

std::vector<std::string> split_dot(const std::string & s)
{
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (c == '.') {out.push_back(cur); cur.clear();} else {cur.push_back(c);}
  }
  out.push_back(cur);
  return out;
}
}  // namespace

class SerialNode : public rclcpp::Node
{
public:
  explicit SerialNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("serial_node", options)
  {
    // ---------------- 串口 ----------------
    port_name_ = get_parameter_or<std::string>("port", "/dev/ttyUSB0");
    baud_ = get_parameter_or<int>("baudrate", 115200);
    const auto parity = get_parameter_or<std::string>("parity", "none");
    const auto stop_bits = get_parameter_or<int>("stop_bits", 1);
    const auto flow = get_parameter_or<std::string>("flow_control", "none");
    reconnect_interval_ = get_parameter_or<double>("reconnect_interval", 2.0);

    // ---------------- 帧信封 ----------------
    env_.has_seq = get_parameter_or<bool>("frame.seq", true);
    env_.has_len = get_parameter_or<bool>("frame.len", true);
    const auto order = get_parameter_or<std::string>("frame.order", "len_seq");
    env_.len_first = (order == "len_seq" || order == "len,seq");
    env_.end_byte = static_cast<uint8_t>(
      get_parameter_or<int>("frame.tx_end", 0) & 0xFF);

    // ---------------- 队列 / 线程 ----------------
    max_queue_ = static_cast<size_t>(get_parameter_or<int>("tx_queue_size", 200));
    const size_t qos_depth = static_cast<size_t>(
      get_parameter_or<int>("tx_qos_depth", 100));
    const auto policy = get_parameter_or<std::string>("drop_policy", "drop_oldest");
    if (policy == "block") {drop_policy_ = DropPolicy::kBlock;}
    else if (policy == "error") {drop_policy_ = DropPolicy::kError;}

    const int io_threads = std::max(1, static_cast<int>(
      get_parameter_or<int>("threads.io", 2)));
    use_tx_thread_ = get_parameter_or<bool>("threads.tx", true);
    (void)get_parameter_or<int>("threads.executor", 3);

    // ---------------- 串口对象 ----------------
    ctx_ = std::make_unique<drivers::common::IoContext>(
      static_cast<size_t>(io_threads));
    drv_ = std::make_unique<drivers::serial_driver::SerialDriver>(*ctx_);

    drivers::serial_driver::SerialPortConfig cfg(
      static_cast<uint32_t>(baud_), to_flow(flow), to_parity(parity), to_stop(stop_bits));
    drv_->init_port(port_name_, cfg);

    // ---------------- 话题 ----------------
    status_pub_ = create_publisher<Status>("serial_status", 10);
    rx_pub_ = create_publisher<MessageRx>("message_rx", 100);

    tx_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions tx_opts;
    tx_opts.callback_group = tx_cb_group_;
    rclcpp::QoS tx_qos{rclcpp::KeepLast(qos_depth)};
    tx_qos.reliable();
    tx_sub_ = create_subscription<MessageTx>(
      "message_tx", tx_qos,
      [this](MessageTx::SharedPtr m) {on_tx_msg(*m);}, tx_opts);

    load_rx();

    // ---------------- 线程 ----------------
    running_.store(true);
    if (use_tx_thread_) {
      tx_thread_ = std::thread([this]() {tx_loop();});
    } else if (drop_policy_ == DropPolicy::kBlock) {
      RCLCPP_WARN(get_logger(), "threads.tx=false 时 block 策略无意义，降级为 drop_oldest");
      drop_policy_ = DropPolicy::kDropOldest;
    }

    // ---------------- 打开 ----------------
    last_attempt_ = std::chrono::steady_clock::now() -
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(reconnect_interval_));
    try_open();
    watchdog_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() {try_open();});

    last_stat_ = std::chrono::steady_clock::now();
    stat_timer_ = create_wall_timer(
      std::chrono::milliseconds(1000), [this]() {publish_stats();});
  }

  ~SerialNode() override
  {
    running_.store(false);
    cv_.notify_all();
    space_cv_.notify_all();
    if (tx_thread_.joinable()) {tx_thread_.join();}
    if (drv_ && drv_->port()) {drv_->port()->close();}
  }

private:
  // ========================= 参数映射 =========================
  static drivers::serial_driver::Parity to_parity(const std::string & s)
  {
    using P = drivers::serial_driver::Parity;
    if (s == "odd") {return P::ODD;}
    if (s == "even") {return P::EVEN;}
    return P::NONE;
  }
  static drivers::serial_driver::StopBits to_stop(int v)
  {
    using S = drivers::serial_driver::StopBits;
    if (v == 2) {return S::TWO;}
    if (v == 15) {return S::ONE_POINT_FIVE;}
    return S::ONE;
  }
  static drivers::serial_driver::FlowControl to_flow(const std::string & s)
  {
    using F = drivers::serial_driver::FlowControl;
    if (s == "hardware") {return F::HARDWARE;}
    if (s == "software") {return F::SOFTWARE;}
    return F::NONE;
  }

  bool field_u8(const std::map<std::string, rclcpp::Parameter> & f,
    const std::string & key, uint8_t & out, const std::string & who)
  {
    auto it = f.find(key);
    if (it == f.end() ||
      it->second.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER)
    {
      RCLCPP_ERROR(get_logger(), "%s 缺少整数字段 %s，跳过", who.c_str(), key.c_str());
      return false;
    }
    const int64_t v = it->second.as_int();
    if (v < 0 || v > 255) {
      RCLCPP_ERROR(get_logger(), "%s.%s=%ld 超出 0~255", who.c_str(), key.c_str(),
        static_cast<long>(v));
      return false;
    }
    out = static_cast<uint8_t>(v);
    return true;
  }

  // ========================= 接收包表 =========================
  void load_rx()
  {
    env_rx_ = env_;
    env_rx_.end_byte = static_cast<uint8_t>(
      get_parameter_or<int>("frame.rx_end", 0) & 0xFF);

    const auto res = list_parameters({"rx"}, 10);
    std::map<std::string, std::map<std::string, rclcpp::Parameter>> groups;
    for (const auto & name : res.names) {
      auto p = split_dot(name);            // rx.<name>.<field>
      if (p.size() != 3 || p[0] != "rx") {continue;}
      groups[p[1]][p[2]] = get_parameter(name);
    }

    bool missing_len = false;
    std::map<usart::Header, usart::PacketSpec> specs;
    for (auto & [name, f] : groups) {
      const std::string who = "rx." + name;
      uint8_t h1 = 0, h2 = 0, len = 0, ct = 2, cr = 0;
      if (!field_u8(f, "head1", h1, who)) {continue;}
      if (!field_u8(f, "head2", h2, who)) {continue;}
      // length 省略或 0 = 变长
      auto it_len = f.find("length");
      if (it_len != f.end() &&
        it_len->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
      {
        len = static_cast<uint8_t>(it_len->second.as_int());
      }
      if (len == 0 && !env_.has_len) {
        RCLCPP_ERROR(
          get_logger(),
          "%s 缺少长度信息：frame.len=false 时必须写 length: N，已跳过", who.c_str());
        missing_len = true;
        continue;
      }
      if (!field_u8(f, "crc_type", ct, who)) {ct = 2;}
      auto it_cr = f.find("crc_range");
      if (it_cr != f.end() &&
        it_cr->second.get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
        it_cr->second.as_string() == "payload")
      {
        cr = 1;
      }
      specs[{h1, h2}] = usart::PacketSpec{len, ct, cr};
    }

    if (missing_len) {
      RCLCPP_ERROR(
        get_logger(),
        "接收方向必须有长度信息：要么 frame.len=true（帧里带长度），"
        "要么每个帧头写 length: N（定长）");
    }
    if (!env_.has_len) {
      RCLCPP_WARN(
        get_logger(),
        "frame.len=false：所有接收帧头都必须写死 length，且不能收变长数据");
    }

    parser_.set_packets(specs);
    parser_.set_envelope(env_rx_);

    RCLCPP_INFO(
      get_logger(), "serial_node 启动: %zu 个 RX 帧头 | 信封: seq=%s len=%s order=%s "
      "tx_end=0x%02X rx_end=0x%02X | 线程: io=%d tx=%s",
      specs.size(), env_.has_seq ? "有" : "无", env_.has_len ? "有" : "无",
      env_.len_first ? "len,seq" : "seq,len", env_.end_byte, env_rx_.end_byte,
      static_cast<int>(get_parameter_or<int>("threads.io", 2)),
      use_tx_thread_ ? "独立" : "回调内");
    for (const auto & [h, spec] : specs) {
      RCLCPP_INFO(
        get_logger(), "  RX %02X %02X len=%s crc=%d range=%s",
        h.first, h.second, spec.length == 0 ? "变长" : std::to_string(spec.length).c_str(),
        spec.crc_type, spec.crc_range ? "payload" : "all");
    }
  }

  // ========================= 发送 =========================
  void on_tx_msg(const MessageTx & m)
  {
    if (m.payload.size() > usart::kMaxPayload) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "payload %zu 超过上限 %zu，丢弃",
        m.payload.size(), usart::kMaxPayload);
      return;
    }
    usart::Frame f;
    f.head1 = m.head1;
    f.head2 = m.head2;
    f.seq = next_seq({m.head1, m.head2});
    f.crc_type = m.crc_type;
    f.crc_range = m.crc_range;
    f.payload = m.payload;
    enqueue(std::move(f));
  }

  uint8_t next_seq(usart::Header h) {return seq_of_[h]++;}

  void enqueue(usart::Frame f)
  {
    if (!use_tx_thread_) {write_frame(f); return;}

    {
      std::unique_lock<std::mutex> lk(mtx_);
      if (drop_policy_ == DropPolicy::kBlock) {
        space_cv_.wait(
          lk, [this]() {return queue_.size() < max_queue_ || !running_.load();});
        if (!running_.load()) {return;}
      } else if (queue_.size() >= max_queue_) {
        if (drop_policy_ == DropPolicy::kError) {
          ++rejected_;
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "队列满，拒绝");
          return;
        }
        queue_.pop_front();
        ++dropped_;
      }
      queue_.push_back(std::move(f));
    }
    cv_.notify_one();
  }

  void tx_loop()
  {
    while (running_.load()) {
      usart::Frame f;
      {
        std::unique_lock<std::mutex> lk(mtx_);
        cv_.wait(lk, [this]() {return !queue_.empty() || !running_.load();});
        if (!running_.load()) {break;}
        f = std::move(queue_.front());
        queue_.pop_front();
      }
      space_cv_.notify_one();
      write_frame(f);
    }
  }

  void write_frame(const usart::Frame & f)
  {
    if (!drv_->port()->is_open()) {return;}
    auto bytes = usart::encode_frame(
      f.head1, f.head2, f.seq, f.payload, f.crc_type, f.crc_range, env_);

    size_t off = 0;
    while (off < bytes.size()) {
      if (!running_.load()) {return;}
      std::vector<uint8_t> chunk(bytes.begin() + static_cast<long>(off), bytes.end());
      size_t n = 0;
      try {
        n = drv_->port()->send(chunk);
      } catch (const std::system_error & e) {
        const int ev = e.code().value();
        if (ev == EAGAIN || ev == EWOULDBLOCK) {
          ++would_block_;
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          continue;
        }
        RCLCPP_ERROR(get_logger(), "写入异常: %s", e.what());
        drv_->port()->close();
        return;
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "写入异常: %s", e.what());
        drv_->port()->close();
        return;
      }
      if (n == 0) {return;}
      off += n;
    }
    ++tx_frames_;
  }

  // ========================= 接收 =========================
  void try_open()
  {
    if (drv_->port()->is_open()) {return;}
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_attempt_).count() <
      reconnect_interval_)
    {
      return;
    }
    last_attempt_ = now;
    try {
      drv_->port()->open();
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "打开 %s 失败: %s",
        port_name_.c_str(), e.what());
      return;
    }
    RCLCPP_INFO(get_logger(), "串口已打开: %s @ %d", port_name_.c_str(), baud_);
    parser_.reset();
    drv_->port()->async_receive(
      [this](std::vector<uint8_t> & buf, const size_t & n) {on_rx(buf, n);});
  }

  void on_rx(std::vector<uint8_t> & buf, const size_t & n)
  {
    if (n == 0) {return;}
    rx_bytes_ += n;
    auto r = parser_.feed(buf.data(), n);
    rx_crc_errors_ += r.crc_errors;
    rx_seq_gaps_ += r.seq_gaps;
    rx_bad_ += r.len_mismatch + r.bad_tail;

    for (const auto & f : r.frames) {
      ++rx_frames_;
      MessageRx out;
      out.head1 = f.head1;
      out.head2 = f.head2;
      out.seq = f.seq;
      out.payload = f.payload;
      rx_pub_->publish(out);
    }
  }

  // ========================= 统计 =========================
  void publish_stats()
  {
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_stat_).count();
    last_stat_ = now;
    if (dt <= 0.0) {return;}

    const uint64_t tf = tx_frames_.load();
    const uint64_t rf = rx_frames_.load();
    const uint32_t tx_rate = static_cast<uint32_t>((tf - last_tx_frames_) / dt);
    const uint32_t rx_rate = static_cast<uint32_t>((rf - last_rx_frames_) / dt);
    last_tx_frames_ = tf;
    last_rx_frames_ = rf;

    const uint64_t dropped = dropped_.load();
    const uint64_t rejected = rejected_.load();
    const uint64_t total = tf + dropped + rejected;

    Status st;
    st.tx_frames = tf;
    st.tx_rate_hz = tx_rate;
    st.tx_dropped = dropped;
    st.tx_rejected = rejected;
    st.tx_queue_depth = static_cast<uint32_t>(queue_depth());
    st.tx_would_block = would_block_.load();
    st.tx_drop_rate = total ? static_cast<float>(dropped + rejected) / total : 0.0f;
    st.rx_frames = rf;
    st.rx_rate_hz = rx_rate;
    st.rx_crc_errors = rx_crc_errors_.load();
    st.rx_bytes = rx_bytes_.load();
    const uint64_t rxtotal = rf + rx_crc_errors_.load();
    st.rx_error_rate =
      rxtotal ? static_cast<float>(rx_crc_errors_.load()) / rxtotal : 0.0f;
    status_pub_->publish(st);

    if (tx_rate || rx_rate || dropped || rejected || rx_crc_errors_.load()) {
      RCLCPP_INFO(
        get_logger(),
        "TX %u 帧/s (累计 %lu 丢 %lu 拒 %lu 队列 %zu) | "
        "RX %u 帧/s (累计 %lu CRC错 %lu 序号缺口 %lu 坏帧 %lu)",
        tx_rate, static_cast<unsigned long>(tf),
        static_cast<unsigned long>(dropped), static_cast<unsigned long>(rejected),
        queue_depth(), rx_rate, static_cast<unsigned long>(rf),
        static_cast<unsigned long>(rx_crc_errors_.load()),
        static_cast<unsigned long>(rx_seq_gaps_.load()),
        static_cast<unsigned long>(rx_bad_.load()));
    }
  }

  size_t queue_depth()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return queue_.size();
  }

  // ========================= 成员 =========================
  std::unique_ptr<drivers::common::IoContext> ctx_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> drv_;
  usart::Parser parser_;
  usart::Envelope env_{};
  usart::Envelope env_rx_{};
  std::map<usart::Header, uint8_t> seq_of_;

  rclcpp::Publisher<MessageRx>::SharedPtr rx_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Subscription<MessageTx>::SharedPtr tx_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::TimerBase::SharedPtr stat_timer_;
  rclcpp::CallbackGroup::SharedPtr tx_cb_group_;

  std::thread tx_thread_;
  std::atomic<bool> running_{false};
  bool use_tx_thread_{true};
  std::mutex mtx_;
  std::condition_variable cv_;
  std::condition_variable space_cv_;
  std::deque<usart::Frame> queue_;

  std::atomic<uint64_t> tx_frames_{0}, dropped_{0}, rejected_{0}, would_block_{0};
  std::atomic<uint64_t> rx_frames_{0}, rx_crc_errors_{0}, rx_bytes_{0},
    rx_seq_gaps_{0}, rx_bad_{0};
  uint64_t last_tx_frames_{0}, last_rx_frames_{0};
  std::chrono::steady_clock::time_point last_stat_{}, last_attempt_{};

  std::string port_name_;
  int baud_{115200};
  size_t max_queue_{200};
  DropPolicy drop_policy_{DropPolicy::kDropOldest};
  double reconnect_interval_{2.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<SerialNode>(options);
  const int exec_threads = node->get_parameter_or<int>("threads.executor", 3);

  if (exec_threads <= 1) {
    rclcpp::spin(node);
  } else {
    rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(), static_cast<size_t>(exec_threads));
    executor.add_node(node);
    executor.spin();
  }
  rclcpp::shutdown();
  return 0;
}
