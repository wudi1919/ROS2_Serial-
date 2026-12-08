// =============================================================================
// usart_node.cpp  ——  统一串口通讯框架节点
//
// 每个包自带帧头，帧头即包类型标识：
//
//   帧: [head1][head2][seq][payload(length)][crc16]
//
// 加/删/改一个通讯包 = 只改 YAML：
//   packets:
//     tx:
//       cmd_a: {head1: 171, head2: 186, length: 4, topic: /cmd_a}
//     rx:
//       state_a: {head1: 192, head2: 208, length: 4, topic: /state_a}
//
// 线程：
//   ROS 回调（入队） → TX 线程（互斥锁 + 队列，保证顺序）
//   串口 → ASIO 线程 → 拆帧 → 按帧头分发到各 rx 话题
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
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "io_context/io_context.hpp"
#include "serial_driver/serial_driver.hpp"

#include "ros2_universal_serial/msg/serial_status.hpp"
#include "ros2_universal_serial/usart.hpp"

using Bytes = std_msgs::msg::UInt8MultiArray;
using Status = ros2_universal_serial::msg::SerialStatus;

namespace
{
enum class DropPolicy {kDropOldest, kBlock, kError};

struct TxPacket
{
  std::string name;
  usart::Header head;
  uint8_t length{0};
  uint8_t crc_type{2};
  uint8_t crc_range{0};
  bool big_endian{false};
  uint8_t field_width{0};
  std::string topic;
  uint8_t seq{0};
  rclcpp::Subscription<Bytes>::SharedPtr sub;
};

struct RxPacket
{
  std::string name;
  usart::Header head;
  uint8_t length{0};
  uint8_t crc_type{2};
  uint8_t crc_range{0};
  bool big_endian{false};
  uint8_t field_width{0};
  std::string topic;
  rclcpp::Publisher<Bytes>::SharedPtr pub;
};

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

class UsartNode : public rclcpp::Node
{
public:
  explicit UsartNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("usart_node", options)
  {
    // ---------------- 串口 ----------------
    port_name_ = get_parameter_or<std::string>("port", "/dev/ttyUSB0");
    baud_ = get_parameter_or<int>("baudrate", 115200);
    const auto parity = get_parameter_or<std::string>("parity", "none");
    const auto stop_bits = get_parameter_or<int>("stop_bits", 1);
    const auto flow = get_parameter_or<std::string>("flow_control", "none");

    reconnect_interval_ = get_parameter_or<double>("reconnect_interval", 2.0);
    max_queue_ = static_cast<size_t>(get_parameter_or<int>("tx_queue_size", 200));
    const size_t qos_depth =
      static_cast<size_t>(get_parameter_or<int>("tx_qos_depth", 100));

    const auto policy = get_parameter_or<std::string>("drop_policy", "drop_oldest");
    // ---- 帧信封配置 ----
    tx_env_.has_seq = get_parameter_or<bool>("frame.seq", true);
    tx_env_.has_len = get_parameter_or<bool>("frame.len", false);
    const auto order = get_parameter_or<std::string>("frame.order", "seq_len");
    tx_env_.len_first = (order == "len_seq" || order == "len,seq" || order == "len_seq");
    const int tx_end = get_parameter_or<int>("frame.tx_end", 0);
    const int rx_end = get_parameter_or<int>("frame.rx_end", 0);
    tx_env_.end_byte = static_cast<uint8_t>(tx_end & 0xFF);
    rx_env_ = tx_env_;
    rx_env_.end_byte = static_cast<uint8_t>(rx_end & 0xFF);

    if (policy == "block") {drop_policy_ = DropPolicy::kBlock;}
    else if (policy == "error") {drop_policy_ = DropPolicy::kError;}

    // ---------------- 线程配置 ----------------
    io_threads_ = std::max(1, static_cast<int>(
      get_parameter_or<int>("threads.io", 2)));
    use_tx_thread_ = get_parameter_or<bool>("threads.tx", true);
    (void)get_parameter_or<int>("threads.executor", 3);   // main 里读

    ctx_ = std::make_unique<drivers::common::IoContext>(
      static_cast<size_t>(io_threads_));
    drv_ = std::make_unique<drivers::serial_driver::SerialDriver>(*ctx_);

    drivers::serial_driver::SerialPortConfig cfg(
      static_cast<uint32_t>(baud_), to_flow(flow), to_parity(parity), to_stop(stop_bits));
    drv_->init_port(port_name_, cfg);

    status_pub_ = create_publisher<Status>("serial_status", 10);

    // ---------------- 包表 ----------------
    tx_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    load_packets(qos_depth);

    // ---------------- 线程 ----------------
    running_.store(true);
    if (use_tx_thread_) {
      tx_thread_ = std::thread([this]() {tx_loop();});
    } else if (drop_policy_ == DropPolicy::kBlock) {
      RCLCPP_WARN(
        get_logger(),
        "threads.tx=false 时 block 策略无意义（写操作就在回调里），已按 drop_oldest 处理");
      drop_policy_ = DropPolicy::kDropOldest;
    }

    // ---------------- 串口打开 ----------------
    last_attempt_ = std::chrono::steady_clock::now() -
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(reconnect_interval_));
    try_open();
    watchdog_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() {try_open();});

    // ---------------- 统计 ----------------
    last_stat_ = std::chrono::steady_clock::now();
    stat_timer_ = create_wall_timer(
      std::chrono::milliseconds(1000), [this]() {publish_stats();});
  }

  ~UsartNode() override
  {
    running_.store(false);
    cv_.notify_all();
    space_cv_.notify_all();
    if (tx_thread_.joinable()) {tx_thread_.join();}
    if (drv_ && drv_->port()) {drv_->port()->close();}
  }

private:
  // ========================= 串口参数映射 =========================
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

  // ========================= 配置解析 =========================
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
      RCLCPP_ERROR(
        get_logger(), "%s.%s=%ld 超出 0~255", who.c_str(), key.c_str(),
        static_cast<long>(v));
      return false;
    }
    out = static_cast<uint8_t>(v);
    return true;
  }

  static bool field_bool(const std::map<std::string, rclcpp::Parameter> & f,
    const std::string & key, const std::string & /*who*/)
  {
    auto it = f.find(key);
    if (it == f.end() ||
      it->second.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
    {
      return false;             // 没配就当作小端（不转换）
    }
    return it->second.as_bool();
  }

  static std::string field_str_opt(
    const std::map<std::string, rclcpp::Parameter> & f,
    const std::string & key, const std::string & def)
  {
    auto it = f.find(key);
    if (it == f.end() ||
      it->second.get_type() != rclcpp::ParameterType::PARAMETER_STRING)
    {
      return def;
    }
    return it->second.as_string();
  }

  bool field_str(const std::map<std::string, rclcpp::Parameter> & f,
    const std::string & key, std::string & out, const std::string & who)
  {
    auto it = f.find(key);
    if (it == f.end() ||
      it->second.get_type() != rclcpp::ParameterType::PARAMETER_STRING)
    {
      RCLCPP_ERROR(get_logger(), "%s 缺少字符串字段 %s，跳过", who.c_str(), key.c_str());
      return false;
    }
    out = it->second.as_string();
    return !out.empty();
  }

  void load_packets(size_t qos_depth)
  {
    const auto res = list_parameters({"packets"}, 10);
    std::map<std::string, std::map<std::string, rclcpp::Parameter>> groups;
    for (const auto & name : res.names) {
      auto p = split_dot(name);            // packets.tx.cmd_a.head1
      if (p.size() != 4 || p[0] != "packets") {continue;}
      groups[p[1] + "." + p[2]][p[3]] = get_parameter(name);
    }

    rclcpp::QoS tx_qos{rclcpp::KeepLast(qos_depth)};
    tx_qos.reliable();
    rclcpp::SubscriptionOptions tx_opts;
    tx_opts.callback_group = tx_cb_group_;

    std::map<usart::Header, std::string> used_heads;
    std::map<usart::Header, usart::PacketSpec> rx_len;

    for (auto & [full, fields] : groups) {
      auto p = split_dot(full);
      const std::string dir = p[0];
      const std::string who = "packets." + full;
      uint8_t h1 = 0, h2 = 0, len = 0, crc_type = 2, crc_range = 0;
      bool big_endian = false;
      uint8_t field_width = 0;
      std::string topic;

      if (!field_u8(fields, "head1", h1, who)) {continue;}
      if (!field_u8(fields, "head2", h2, who)) {continue;}
      if (!field_u8(fields, "length", len, who)) {continue;}
      if (len > usart::kMaxPayload) {
        RCLCPP_ERROR(get_logger(), "%s.length=%u 超过上限", who.c_str(), len);
        continue;
      }
      if (!field_u8(fields, "crc_type", crc_type, who)) {continue;}
      if (crc_type > 3) {
        RCLCPP_ERROR(
          get_logger(), "%s.crc_type=%u 只支持 0/1/2/3 "
          "(0=无 1=CRC8/ATM 2=CRC16/MODBUS 3=CRC8/Dallas)", who.c_str(), crc_type);
        continue;
      }
      const auto range_str = field_str_opt(fields, "crc_range", "all");
      if (range_str == "payload") {
        crc_range = 1;
      } else if (range_str != "all" && !range_str.empty()) {
        RCLCPP_ERROR(
          get_logger(), "%s.crc_range=%s 只支持 all / payload", who.c_str(),
          range_str.c_str());
        continue;
      }
      big_endian = field_bool(fields, "big_endian", who);
      if (big_endian) {
        if (!field_u8(fields, "field_width", field_width, who)) {continue;}
        if (field_width == 0 || (len % field_width) != 0) {
          RCLCPP_ERROR(
            get_logger(), "%s: length=%u 不能被 field_width=%u 整除，跳过",
            who.c_str(), len, field_width);
          continue;
        }
      }
      if (!field_str(fields, "topic", topic, who)) {continue;}

      const usart::Header h{h1, h2};
      if (used_heads.count(h)) {
        RCLCPP_ERROR(
          get_logger(), "%s 的帧头 %02X %02X 与 %s 重复，跳过",
          who.c_str(), h1, h2, used_heads[h].c_str());
        continue;
      }
      used_heads[h] = who;

      if (dir == "tx") {
        const size_t idx = tx_packets_.size();
        TxPacket pk;
        pk.name = p[1];
        pk.head = h;
        pk.length = len;
        pk.crc_type = crc_type;
        pk.crc_range = crc_range;
        pk.big_endian = big_endian;
        pk.field_width = field_width;
        pk.topic = topic;
        pk.sub = create_subscription<Bytes>(
          topic, tx_qos,
          [this, idx](Bytes::SharedPtr msg) {on_business_msg(msg, idx);},
          tx_opts);
        tx_packets_.push_back(std::move(pk));
      } else if (dir == "rx") {
        RxPacket pk;
        pk.name = p[1];
        pk.head = h;
        pk.length = len;
        pk.crc_type = crc_type;
        pk.crc_range = crc_range;
        pk.big_endian = big_endian;
        pk.field_width = field_width;
        pk.topic = topic;
        pk.pub = create_publisher<Bytes>(topic, 10);
        rx_packets_.push_back(std::move(pk));
        rx_len[h] = usart::PacketSpec{len, crc_type, crc_range};
      } else {
        RCLCPP_ERROR(get_logger(), "%s 方向 %s 无效", who.c_str(), dir.c_str());
      }
    }

    // 建完成后才能取地址（避免 vector 扩容导致指针失效）
    for (auto & p : rx_packets_) {
      rx_by_head_[p.head] = &p;
    }
    parser_.set_packets(rx_len);
    parser_.set_envelope(rx_env_);

    RCLCPP_INFO(
      get_logger(), "usart_node 启动: %zu 个 TX 包, %zu 个 RX 包 | "
      "线程: io=%d tx=%s | 信封: seq=%s len=%s order=%s tx_end=0x%02X rx_end=0x%02X",
      tx_packets_.size(), rx_packets_.size(), io_threads_,
      use_tx_thread_ ? "独立" : "回调内",
      tx_env_.has_seq ? "有" : "无", tx_env_.has_len ? "有" : "无",
      tx_env_.len_first ? "len,seq" : "seq,len",
      tx_env_.end_byte, rx_env_.end_byte);
    for (const auto & p : tx_packets_) {
      RCLCPP_INFO(
        get_logger(), "  TX %02X %02X len=%-3d crc=%d %s %-10s -> %s",
        static_cast<int>(p.head.first), static_cast<int>(p.head.second),
        static_cast<int>(p.length), static_cast<int>(p.crc_type),
        p.big_endian ? "大端" : "小端", p.name.c_str(), p.topic.c_str());
    }
    for (const auto & p : rx_packets_) {
      RCLCPP_INFO(
        get_logger(), "  RX %02X %02X len=%-3d crc=%d %s %-10s -> %s",
        static_cast<int>(p.head.first), static_cast<int>(p.head.second),
        static_cast<int>(p.length), static_cast<int>(p.crc_type),
        p.big_endian ? "大端" : "小端", p.name.c_str(), p.topic.c_str());
    }
  }

  // ========================= 发送 =========================
  void on_business_msg(const Bytes::SharedPtr msg, size_t idx)
  {
    if (idx >= tx_packets_.size()) {return;}
    TxPacket & pk = tx_packets_[idx];

    std::vector<uint8_t> payload(pk.length, 0);
    const size_t n = std::min(msg->data.size(), static_cast<size_t>(pk.length));
    std::copy(msg->data.begin(), msg->data.begin() + static_cast<long>(n),
      payload.begin());

    if (msg->data.size() != pk.length) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "包 %s 期望 %u 字节，实际 %zu（已截断/补零）",
        pk.name.c_str(), pk.length, msg->data.size());
    }

    if (pk.big_endian) {
      usart::swap_field_endian(payload, pk.field_width);
    }

    usart::Frame f;
    f.head1 = pk.head.first;
    f.head2 = pk.head.second;
    f.seq = pk.seq++;
    f.crc_type = pk.crc_type;
    f.crc_range = pk.crc_range;
    f.payload = std::move(payload);
    enqueue(std::move(f));
  }

  void enqueue(usart::Frame f)
  {
    if (!use_tx_thread_) {
      write_frame(f);            // 无 TX 线程：在回调线程里直接写
      return;
    }
    {
      std::unique_lock<std::mutex> lk(mtx_);
      if (drop_policy_ == DropPolicy::kBlock) {
        space_cv_.wait(
          lk, [this]() {return queue_.size() < max_queue_ || !running_.load();});
        if (!running_.load()) {return;}
      } else if (queue_.size() >= max_queue_) {
        if (drop_policy_ == DropPolicy::kError) {
          ++rejected_;
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 2000, "发送队列满，拒绝本帧");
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
      f.head1, f.head2, f.seq, f.payload, f.crc_type, f.crc_range, tx_env_);
    size_t off = 0;
    while (off < bytes.size()) {
      if (!running_.load()) {
        return;                 // 退出中：不再重试，避免 join 卡死
      }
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
    arm_receive();
  }

  void arm_receive()
  {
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
    rx_unknown_ += r.unknown_head;

    for (const auto & f : r.frames) {
      ++rx_frames_;
      auto it = rx_by_head_.find(header_of(f));
      if (it == rx_by_head_.end() || it->second == nullptr) {continue;}
      Bytes out;
      out.data = f.payload;
      if (it->second->big_endian) {
        usart::swap_field_endian(out.data, it->second->field_width);
      }
      it->second->pub->publish(out);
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
        "RX %u 帧/s (累计 %lu CRC错 %lu 序号缺口 %lu 未知字节 %lu)",
        tx_rate, static_cast<unsigned long>(tf),
        static_cast<unsigned long>(dropped), static_cast<unsigned long>(rejected),
        queue_depth(), rx_rate, static_cast<unsigned long>(rf),
        static_cast<unsigned long>(rx_crc_errors_.load()),
        static_cast<unsigned long>(rx_seq_gaps_.load()),
        static_cast<unsigned long>(rx_unknown_.load()));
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

  std::vector<TxPacket> tx_packets_;
  std::vector<RxPacket> rx_packets_;
  std::map<usart::Header, const RxPacket *> rx_by_head_;

  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::TimerBase::SharedPtr stat_timer_;
  rclcpp::CallbackGroup::SharedPtr tx_cb_group_;

  std::thread tx_thread_;
  std::atomic<bool> running_{false};
  bool use_tx_thread_{true};
  int io_threads_{2};
  std::mutex mtx_;
  std::condition_variable cv_;
  std::condition_variable space_cv_;
  std::deque<usart::Frame> queue_;

  std::atomic<uint64_t> tx_frames_{0}, dropped_{0}, rejected_{0}, would_block_{0};
  std::atomic<uint64_t> rx_frames_{0}, rx_crc_errors_{0}, rx_bytes_{0},
    rx_seq_gaps_{0}, rx_unknown_{0};
  uint64_t last_tx_frames_{0}, last_rx_frames_{0};
  std::chrono::steady_clock::time_point last_stat_{}, last_attempt_{};

  std::string port_name_;
  int baud_{115200};
  size_t max_queue_{200};
  DropPolicy drop_policy_{DropPolicy::kDropOldest};
  usart::Envelope tx_env_{};
  usart::Envelope rx_env_{};
  double reconnect_interval_{2.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<UsartNode>(options);

  const int exec_threads = node->get_parameter_or<int>("threads.executor", 3);

  if (exec_threads <= 1) {
    // 单线程执行器：行为接近原版 serial_driver_node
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
