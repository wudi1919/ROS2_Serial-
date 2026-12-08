// =============================================================================
// uart_node.cpp —— 下游串口节点
//
// 只做：已经打包好的 id+payload <-> 帧 <-> 串口。
// 不感知业务话题、不感知消息类型、没有 Codec。
//
//   /packet_tx (id + payload) ──> 组帧 ──> 串口
//   /packet_rx (id + seq + payload) <── 拆帧 <── 串口
// =============================================================================

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include "usart_crc/crc.hpp"
#include "usart_interfaces/msg/packet_rx.hpp"
#include "usart_interfaces/msg/packet_tx.hpp"
#include "usart_protocol/frame.hpp"
#include "usart_protocol/protocol_manager.hpp"
#include "usart_protocol/seq_tracker.hpp"
#include "usart_transport/serial_port.hpp"

namespace usart_driver
{

namespace
{
// 把"取值必须合法"的错误统一成可读的字符串
bool fail(std::string & err, const std::string & msg)
{
  err = msg;
  return false;
}

bool check_int_range(const char * name, long v, long lo, long hi, std::string & err)
{
  if (v < lo || v > hi) {
    return fail(err, std::string(name) + "=" + std::to_string(v) +
           " 超出范围 [" + std::to_string(lo) + ", " + std::to_string(hi) + "]");
  }
  return true;
}

bool check_finite_range(const char * name, double v, double lo, double hi,
  std::string & err)
{
  if (!std::isfinite(v)) {
    return fail(err, std::string(name) + " 必须是有限数（NaN/inf 不允许）");
  }
  if (v < lo || v > hi) {
    return fail(err, std::string(name) + "=" + std::to_string(v) +
           " 超出范围 [" + std::to_string(lo) + ", " + std::to_string(hi) + "]");
  }
  return true;
}
}  // namespace

using PacketTx = usart_interfaces::msg::PacketTx;
using PacketRx = usart_interfaces::msg::PacketRx;

enum class SendPolicy : uint8_t {kFifo = 0, kLatest = 1};

struct TxRule
{
  uint8_t id{0};
  SendPolicy policy{SendPolicy::kFifo};
};

// 发送队列：多话题共用，单线程消费
class TxBuffer
{
public:
  TxBuffer(size_t capacity, const std::map<uint8_t, SendPolicy> & policies)
  : capacity_(capacity), policies_(policies) {}

  void push(const usart_protocol::Frame & f)
  {
    std::unique_lock<std::mutex> lk(mtx_);
    const SendPolicy pol = policy_of(f.id);

    if (pol == SendPolicy::kLatest) {
      auto it = latest_idx_.find(f.id);
      if (it != latest_idx_.end() && it->second < queue_.size()) {
        queue_[it->second] = f;
        ++replaced_;
        cv_.notify_one();
        return;
      }
    }
    if (queue_.size() >= capacity_) {
      ++dropped_;
      return;
    }
    latest_idx_[f.id] = queue_.size();
    queue_.push_back(f);
    cv_.notify_one();
  }

  bool wait_pop(usart_protocol::Frame & out, const std::atomic<bool> & running)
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
  std::deque<usart_protocol::Frame> queue_;
  std::map<uint8_t, size_t> latest_idx_;
  uint64_t dropped_{0};
  uint64_t replaced_{0};
};

// 接收队列：RX 线程写，ROS 定时器读
class RxBuffer
{
public:
  explicit RxBuffer(size_t capacity) : capacity_(capacity) {}

  void push(const usart_protocol::Frame & f)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (queue_.size() >= capacity_) {
      queue_.pop_front();
      ++dropped_;
    }
    queue_.push_back(f);
  }

  bool pop(usart_protocol::Frame & out)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (queue_.empty()) {return false;}
    out = std::move(queue_.front());
    queue_.pop_front();
    return true;
  }

  uint64_t dropped() const
  {
    std::lock_guard<std::mutex> lk(mtx_);
    return dropped_;
  }

private:
  size_t capacity_;
  mutable std::mutex mtx_;
  std::deque<usart_protocol::Frame> queue_;
  uint64_t dropped_{0};
};

class UartNode : public rclcpp::Node
{
public:
  explicit UartNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("uart_node", options)
  {
    const std::string path = get_parameter_or<std::string>("config_file", "");
    std::string err;
    if (path.empty() || !load_config(path, err)) {
      if (path.empty()) {err = "必须通过参数 config_file 指定 YAML";}
      RCLCPP_FATAL(get_logger(), "配置加载失败: %s", err.c_str());
      throw std::runtime_error(err);
    }

    // 命令行覆盖串口参数
    for (const auto & name : list_parameters({}, 0).names) {
      if (name == "device") {
        serial_cfg_.device = get_parameter("device").as_string();
      } else if (name == "baudrate") {
        serial_cfg_.baudrate = static_cast<int>(get_parameter("baudrate").as_int());
      }
    }

    port_ = std::make_unique<usart_transport::SerialPort>(serial_cfg_);
    protocol_ = std::make_unique<usart_protocol::ProtocolManager>(proto_cfg_);
    tx_buffer_ = std::make_unique<TxBuffer>(tx_capacity_, policies_);
    rx_buffer_ = std::make_unique<RxBuffer>(rx_capacity_);

    RxBuffer * rx = rx_buffer_.get();
    (void)rx;

    rx_pub_ = create_publisher<PacketRx>("packet_rx", 100);
    tx_sub_ = create_subscription<PacketTx>(
      "packet_tx", 100, [this](PacketTx::SharedPtr m) {on_tx(*m);});

    RCLCPP_INFO(
      get_logger(), "uart_node 启动（只做串口）| SOF=0x%02X VER=0x%02X CRC=%s range=%s",
      proto_cfg_.sof, proto_cfg_.version, usart_crc::to_string(proto_cfg_.crc_type),
      proto_cfg_.crc_range == usart_protocol::CrcRange::kPayload ? "payload" : "all");

    running_.store(true);
    last_open_try_ = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    try_open();

    tx_thread_ = std::thread([this]() {tx_loop();});
    rx_thread_ = std::thread([this]() {rx_loop();});

    open_timer_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() {try_open();});
    rx_timer_ = create_wall_timer(
      std::chrono::milliseconds(1), [this]() {drain_rx();});
    stat_timer_ = create_wall_timer(
      std::chrono::seconds(1), [this]() {report();});
  }

  ~UartNode() override
  {
    running_.store(false);
    if (tx_buffer_) {tx_buffer_->wake();}
    if (port_) {port_->close();}
    if (tx_thread_.joinable()) {tx_thread_.join();}
    if (rx_thread_.joinable()) {rx_thread_.join();}
  }

  int executor_threads() const {return executor_threads_;}

private:
  bool load_config(const std::string & path, std::string & err)
  {
    YAML::Node root;
    try {
      root = YAML::LoadFile(path);
    } catch (const std::exception & e) {
      err = std::string("读取 YAML 失败: ") + e.what();
      return false;
    }

    const YAML::Node u = root["uart"] ? root["uart"] : root;
    if (!u) {err = "缺少顶层 uart 节点"; return false;}

    if (auto s = u["serial"]) {
      if (s["device"]) {serial_cfg_.device = s["device"].as<std::string>();}
      if (s["baudrate"]) {serial_cfg_.baudrate = s["baudrate"].as<int>();}
      if (s["parity"]) {serial_cfg_.parity = s["parity"].as<std::string>();}
      if (s["stop_bits"]) {serial_cfg_.stop_bits = s["stop_bits"].as<int>();}
      if (s["reconnect_interval"]) {
        serial_cfg_.reconnect_interval = s["reconnect_interval"].as<double>();
      }
    }

    if (auto p = u["protocol"]) {
      if (p["sof"]) {proto_cfg_.sof = static_cast<uint8_t>(p["sof"].as<int>());}
      if (p["version"]) {
        proto_cfg_.version = static_cast<uint8_t>(p["version"].as<int>());
      }
      if (p["max_payload"]) {proto_cfg_.max_payload = p["max_payload"].as<size_t>();}
      if (p["seq_check"]) {seq_check_ = p["seq_check"].as<bool>();}
      if (auto c = p["crc"]) {
        const std::string t = c["type"] ? c["type"].as<std::string>() : "crc8_atm";
        if (!usart_crc::from_string(t, proto_cfg_.crc_type)) {
          err = "crc.type=" + t +
            " 只支持 none/crc8_atm/crc16_modbus/crc8_dallas";
          return false;
        }
        const std::string rg = c["range"] ? c["range"].as<std::string>() : "all";
        if (rg == "payload") {
          proto_cfg_.crc_range = usart_protocol::CrcRange::kPayload;
        } else if (rg != "all") {
          err = "crc.range 只支持 all/payload";
          return false;
        }
      }
    }

    if (auto q = u["queues"]) {
      if (q["tx_capacity"]) {tx_capacity_ = q["tx_capacity"].as<size_t>();}
      if (q["rx_capacity"]) {rx_capacity_ = q["rx_capacity"].as<size_t>();}
    }
    if (auto t = u["threads"]) {
      if (t["executor"]) {executor_threads_ = t["executor"].as<int>();}
    }

    if (auto tp = u["tx_policies"]) {
      for (const auto & item : tp) {
        TxRule r;
        r.id = static_cast<uint8_t>(item["id"].as<int>());
        const std::string pol = item["policy"] ? item["policy"].as<std::string>() : "fifo";
        if (pol == "latest") {r.policy = SendPolicy::kLatest;}
        else if (pol != "fifo") {
          err = "policy=" + pol + " 只支持 fifo/latest";
          return false;
        }
        policies_[r.id] = r.policy;
      }
    }

    // 收发统一：一个开关控制两端
    tx_seq_.set_enabled(seq_check_);
    rx_seq_.set_enabled(seq_check_);

    return validate(err);
  }

  // 逐项校验，报错信息带取值范围
  bool validate(std::string & err) const
  {
    static const int kBauds[] = {9600, 19200, 38400, 57600, 115200,
      230400, 460800, 921600};
    bool baud_ok = false;
    for (int b : kBauds) {
      if (serial_cfg_.baudrate == b) {baud_ok = true; break;}
    }
    if (!baud_ok) {
      return fail(err, "serial.baudrate=" + std::to_string(serial_cfg_.baudrate) +
             " 不支持，可选：9600/19200/38400/57600/115200/230400/460800/921600");
    }
    if (serial_cfg_.stop_bits != 1 && serial_cfg_.stop_bits != 2) {
      return fail(err, "serial.stop_bits=" + std::to_string(serial_cfg_.stop_bits) +
             " 只支持 1 或 2");
    }
    if (serial_cfg_.parity != "none" && serial_cfg_.parity != "odd" &&
      serial_cfg_.parity != "even")
    {
      return fail(err, "serial.parity=" + serial_cfg_.parity +
             " 只支持 none/odd/even");
    }
    if (!check_finite_range("serial.reconnect_interval",
        serial_cfg_.reconnect_interval, 0.0, 3600.0, err)) {return false;}

    if (!check_int_range("protocol.max_payload",
        static_cast<long>(proto_cfg_.max_payload), 1, 250, err)) {return false;}

    if (!check_int_range("queues.tx_capacity",
        static_cast<long>(tx_capacity_), 1, 100000, err)) {return false;}
    if (!check_int_range("queues.rx_capacity",
        static_cast<long>(rx_capacity_), 1, 100000, err)) {return false;}
    if (!check_int_range("threads.executor", executor_threads_, 1, 8, err)) {
      return false;
    }
    return true;
  }

  void try_open()
  {
    if (port_->is_open()) {return;}
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_open_try_).count() <
      serial_cfg_.reconnect_interval)
    {
      return;
    }
    last_open_try_ = now;
    if (port_->open()) {
      RCLCPP_INFO(
        get_logger(), "串口已打开: %s @ %d", serial_cfg_.device.c_str(),
        serial_cfg_.baudrate);
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "打开 %s 失败: %s",
        serial_cfg_.device.c_str(), port_->error().c_str());
    }
  }

  void on_tx(const PacketTx & m)
  {
    if (m.payload.size() > proto_cfg_.max_payload) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "ID=0x%02X payload %zu 超过上限 %zu",
        m.id, m.payload.size(), proto_cfg_.max_payload);
      return;
    }
    usart_protocol::Frame f;
    f.id = m.id;
    f.payload = m.payload;
    tx_buffer_->push(f);
  }

  void tx_loop()
  {
    while (running_.load()) {
      usart_protocol::Frame f;
      if (!tx_buffer_->wait_pop(f, running_)) {break;}

      f.seq = seq_[f.id]++;
      if (tx_seq_.check(f.id, f.seq) != usart_protocol::SeqTracker::Status::kOk) {
        ++tx_seq_errors_;
      }
      const auto bytes = protocol_->build(f);

      size_t off = 0;
      while (off < bytes.size() && running_.load()) {
        const ssize_t n = port_->write(bytes.data() + off, bytes.size() - off);
        if (n < 0) {++write_errors_; break;}
        if (n == 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          continue;
        }
        off += static_cast<size_t>(n);
      }
      if (off == bytes.size()) {++tx_frames_;}
    }
  }

  void rx_loop()
  {
    uint8_t buf[256];
    while (running_.load()) {
      const ssize_t n = port_->read(buf, sizeof(buf), 100);
      if (n < 0) {
        if (!running_.load()) {break;}
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        continue;
      }
      if (n == 0) {continue;}

      auto r = protocol_->feed(buf, static_cast<size_t>(n));
      crc_errors_ += r.crc_errors;
      len_errors_ += r.len_errors;
      resync_bytes_ += r.resync_bytes;
      for (const auto & f : r.frames) {
        if (rx_seq_.check(f.id, f.seq) != usart_protocol::SeqTracker::Status::kOk) {
          ++rx_seq_errors_;
        }
        rx_buffer_->push(f);
      }
    }
  }

  void drain_rx()
  {
    usart_protocol::Frame f;
    int budget = 200;
    while (budget-- > 0 && rx_buffer_->pop(f)) {
      PacketRx out;
      out.id = f.id;
      out.seq = f.seq;
      out.payload = f.payload;
      rx_pub_->publish(out);
      ++rx_frames_;
    }
  }

  void report()
  {
    RCLCPP_INFO(
      get_logger(),
      "TX %lu 帧 (丢 %lu 替换 %lu 写错 %lu 队列 %zu) | "
      "RX %lu 帧 (CRC错 %lu 长度错 %lu 重同步 %lu 队列丢 %lu)%s",
      static_cast<unsigned long>(tx_frames_.load()),
      static_cast<unsigned long>(tx_buffer_->dropped()),
      static_cast<unsigned long>(tx_buffer_->replaced()),
      static_cast<unsigned long>(write_errors_.load()), tx_buffer_->depth(),
      static_cast<unsigned long>(rx_frames_.load()),
      static_cast<unsigned long>(crc_errors_.load()),
      static_cast<unsigned long>(len_errors_.load()),
      static_cast<unsigned long>(resync_bytes_.load()),
      static_cast<unsigned long>(rx_buffer_->dropped()),
      seq_suffix().c_str());
  }

  usart_transport::SerialConfig serial_cfg_;
  usart_protocol::ProtocolConfig proto_cfg_;
  std::map<uint8_t, SendPolicy> policies_;
  size_t tx_capacity_{200};
  size_t rx_capacity_{200};
  int executor_threads_{3};
  bool seq_check_{false};
  usart_protocol::SeqTracker tx_seq_;
  usart_protocol::SeqTracker rx_seq_;

  std::unique_ptr<usart_transport::SerialPort> port_;
  std::unique_ptr<usart_protocol::ProtocolManager> protocol_;
  std::unique_ptr<TxBuffer> tx_buffer_;
  std::unique_ptr<RxBuffer> rx_buffer_;

  rclcpp::Publisher<PacketRx>::SharedPtr rx_pub_;
  rclcpp::Subscription<PacketTx>::SharedPtr tx_sub_;

  std::thread tx_thread_, rx_thread_;
  std::atomic<bool> running_{false};
  std::chrono::steady_clock::time_point last_open_try_{};
  rclcpp::TimerBase::SharedPtr open_timer_, rx_timer_, stat_timer_;

  std::atomic<uint64_t> tx_frames_{0}, write_errors_{0};
  std::atomic<uint64_t> rx_frames_{0}, crc_errors_{0};
  std::atomic<uint64_t> len_errors_{0}, resync_bytes_{0};
  std::map<uint8_t, uint8_t> seq_;
  std::atomic<uint64_t> tx_seq_errors_{0};
  std::atomic<uint64_t> rx_seq_errors_{0};

  // SEQ 检测关闭时，日志里不出现这一段
  std::string seq_suffix() const
  {
    if (!seq_check_) {return "";}
    char buf[128];
    snprintf(
      buf, sizeof(buf), " | SEQ 缺口 %lu 重复 %lu 乱序 %lu | TX SEQ异常 %lu",
      static_cast<unsigned long>(rx_seq_.gaps()),
      static_cast<unsigned long>(rx_seq_.duplicates()),
      static_cast<unsigned long>(rx_seq_.out_of_order()),
      static_cast<unsigned long>(tx_seq_errors_.load()));
    return buf;
  }
};

}  // namespace usart_driver

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  std::shared_ptr<usart_driver::UartNode> node;
  try {
    node = std::make_shared<usart_driver::UartNode>(options);
  } catch (const std::exception & e) {
    fprintf(stderr, "启动失败: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }

  const int n = node->executor_threads();
  if (n <= 1) {
    rclcpp::spin(node);
  } else {
    rclcpp::executors::MultiThreadedExecutor exec(
      rclcpp::ExecutorOptions(), static_cast<size_t>(n));
    exec.add_node(node);
    exec.spin();
  }
  rclcpp::shutdown();
  return 0;
}
