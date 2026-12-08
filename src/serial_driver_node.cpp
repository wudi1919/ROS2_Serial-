// =============================================================================
// serial_driver_node.cpp —— 组装层
//
//   SubscriberManager ──> TxBuffer ──> TX 线程 ──> ProtocolManager ──> SerialPort
//   SerialPort ──> RX 线程 ──> ProtocolManager ──> RxBuffer ──> PublisherManager
//
// 配置全部来自 YAML。串口 / 协议 / 编解码 / 路由 各自独立，互不感知。
// =============================================================================

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include "ros2_universal_serial/protocol/crc.hpp"
#include "ros2_universal_serial/protocol/protocol_manager.hpp"
#include "ros2_universal_serial/ros_interface/publisher_manager.hpp"
#include "ros2_universal_serial/ros_interface/router.hpp"
#include "ros2_universal_serial/ros_interface/subscriber_manager.hpp"
#include "ros2_universal_serial/transport/rx_buffer.hpp"
#include "ros2_universal_serial/transport/serial_port.hpp"
#include "ros2_universal_serial/transport/tx_buffer.hpp"

namespace serial_driver
{

namespace
{
CrcType parse_crc_type(const std::string & t, std::string & err)
{
  if (t == "none") {return CrcType::kNone;}
  if (t == "crc8_atm") {return CrcType::kCrc8Atm;}
  if (t == "crc16_modbus") {return CrcType::kCrc16Modbus;}
  if (t == "crc8_dallas") {return CrcType::kCrc8Dallas;}
  err = "crc.type=" + t + " 只支持 none/crc8_atm/crc16_modbus/crc8_dallas";
  return CrcType::kNone;
}
}  // namespace

class SerialDriverNode : public rclcpp::Node
{
public:
  explicit SerialDriverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("serial_driver_node", options)
  {
    const std::string path = get_parameter_or<std::string>("config_file", "");
    std::string err;
    if (path.empty() || !load_config(path, err)) {
      if (path.empty()) {err = "必须通过参数 config_file 指定 YAML";}
      RCLCPP_FATAL(get_logger(), "配置加载失败: %s", err.c_str());
      throw std::runtime_error(err);
    }

    // 允许命令行覆盖串口参数（未提供则用 YAML）
    for (const auto & name : list_parameters({}, 0).names) {
      if (name == "device") {
        serial_cfg_.device = get_parameter("device").as_string();
      } else if (name == "baudrate") {
        serial_cfg_.baudrate = static_cast<int>(get_parameter("baudrate").as_int());
      }
    }

    port_ = std::make_unique<SerialPort>(serial_cfg_);
    protocol_ = std::make_unique<ProtocolManager>(protocol_cfg_);
    tx_buffer_ = std::make_unique<TxBuffer>(tx_capacity_, policies_);
    rx_buffer_ = std::make_unique<RxBuffer>(rx_capacity_);

    subs_ = std::make_unique<SubscriberManager>(*this, *tx_buffer_);
    pubs_ = std::make_unique<PublisherManager>(*this);

    const size_t n_tx = subs_->create(router_cfg_.packets, err);
    if (!err.empty()) {
      RCLCPP_FATAL(get_logger(), "订阅创建失败: %s", err.c_str());
      throw std::runtime_error(err);
    }
    const size_t n_rx = pubs_->create(router_cfg_.packets, err);
    if (!err.empty()) {
      RCLCPP_FATAL(get_logger(), "发布创建失败: %s", err.c_str());
      throw std::runtime_error(err);
    }

    RCLCPP_INFO(
      get_logger(), "serial_driver_node 启动: %zu TX 包, %zu RX 包 | "
      "SOF=0x%02X VER=0x%02X CRC=%s range=%s",
      n_tx, n_rx, protocol_cfg_.sof, protocol_cfg_.version,
      crc_name(protocol_cfg_.crc_type),
      protocol_cfg_.crc_range == CrcRange::kPayload ? "payload" : "all");
    for (const auto & p : router_cfg_.packets) {
      RCLCPP_INFO(
        get_logger(), "  %s ID=0x%02X %-12s %-16s -> %s",
        p.direction == Direction::kTx ? "TX" : "RX", p.id, p.name.c_str(),
        p.codec.c_str(), p.topic.c_str());
    }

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

  ~SerialDriverNode() override
  {
    running_.store(false);
    if (tx_buffer_) {tx_buffer_->wake();}
    if (port_) {port_->close();}
    if (tx_thread_.joinable()) {tx_thread_.join();}
    if (rx_thread_.joinable()) {rx_thread_.join();}
  }

private:
  static const char * crc_name(CrcType t)
  {
    switch (t) {
      case CrcType::kNone: return "none";
      case CrcType::kCrc8Atm: return "crc8_atm";
      case CrcType::kCrc16Modbus: return "crc16_modbus";
      default: return "crc8_dallas";
    }
  }

  bool load_config(const std::string & path, std::string & err)
  {
    YAML::Node root;
    try {
      root = YAML::LoadFile(path);
    } catch (const std::exception & e) {
      err = std::string("读取 YAML 失败: ") + e.what();
      return false;
    }

    const YAML::Node u = root["serial_driver"] ? root["serial_driver"] : root;
    if (!u) {err = "缺少顶层 serial_driver 节点"; return false;}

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
      if (p["sof"]) {protocol_cfg_.sof = static_cast<uint8_t>(p["sof"].as<int>());}
      if (p["version"]) {
        protocol_cfg_.version = static_cast<uint8_t>(p["version"].as<int>());
      }
      if (p["max_payload"]) {
        protocol_cfg_.max_payload = p["max_payload"].as<size_t>();
      }
      if (auto c = p["crc"]) {
        const std::string t = c["type"] ? c["type"].as<std::string>() : "crc8_atm";
        protocol_cfg_.crc_type = parse_crc_type(t, err);
        if (!err.empty()) {return false;}
        const std::string rg = c["range"] ? c["range"].as<std::string>() : "all";
        if (rg == "payload") {protocol_cfg_.crc_range = CrcRange::kPayload;}
        else if (rg != "all") {err = "crc.range 只支持 all/payload"; return false;}
      }
    }

    if (auto q = u["queues"]) {
      if (q["tx_capacity"]) {tx_capacity_ = q["tx_capacity"].as<size_t>();}
      if (q["rx_capacity"]) {rx_capacity_ = q["rx_capacity"].as<size_t>();}
    }
    if (auto t = u["threads"]) {
      if (t["executor"]) {executor_threads_ = t["executor"].as<int>();}
    }

    auto pk = u["packets"];
    if (!pk || !pk.IsSequence()) {err = "packets 必须是列表"; return false;}

    for (const auto & item : pk) {
      PacketConfig p;
      if (!item["name"] || !item["id"] || !item["topic"] || !item["codec"]) {
        err = "每个 packet 必须包含 name/id/topic/codec";
        return false;
      }
      p.name = item["name"].as<std::string>();
      p.id = static_cast<uint8_t>(item["id"].as<int>());
      p.topic = item["topic"].as<std::string>();
      p.codec = item["codec"].as<std::string>();

      const std::string dir = item["direction"] ? item["direction"].as<std::string>() : "rx";
      if (dir == "tx") {p.direction = Direction::kTx;}
      else if (dir == "rx") {p.direction = Direction::kRx;}
      else {err = "packet " + p.name + ".direction=" + dir + " 只支持 tx/rx"; return false;}

      if (item["qos_depth"]) {p.qos_depth = item["qos_depth"].as<size_t>();}

      SendPolicy pol = SendPolicy::kFifo;
      if (item["policy"]) {
        const std::string v = item["policy"].as<std::string>();
        if (v == "latest") {pol = SendPolicy::kLatest;}
        else if (v != "fifo") {
          err = "packet " + p.name + ".policy=" + v + " 只支持 fifo/latest";
          return false;
        }
      }
      policies_[p.id] = pol;
      router_cfg_.packets.push_back(std::move(p));
    }

    if (!validate_router_config(router_cfg_, err)) {return false;}
    if (tx_capacity_ == 0) {err = "queues.tx_capacity 必须 > 0"; return false;}
    if (rx_capacity_ == 0) {err = "queues.rx_capacity 必须 > 0"; return false;}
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
      ++reopen_count_;
      RCLCPP_INFO(
        get_logger(), "串口已打开: %s @ %d", serial_cfg_.device.c_str(),
        serial_cfg_.baudrate);
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "打开 %s 失败: %s",
        serial_cfg_.device.c_str(), port_->error().c_str());
    }
  }

  void tx_loop()
  {
    while (running_.load()) {
      Frame f;
      if (!tx_buffer_->wait_pop(f, running_)) {break;}

      f.seq = seq_[f.id]++;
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
      if (off == bytes.size()) {++tx_frames_; ++tx_bytes_;}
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

      rx_bytes_ += static_cast<uint64_t>(n);
      auto r = protocol_->feed(buf, static_cast<size_t>(n));
      crc_errors_ += r.crc_errors;
      len_errors_ += r.len_errors;
      resync_bytes_ += r.resync_bytes;
      for (const auto & f : r.frames) {rx_buffer_->push(f);}
    }
  }

  void drain_rx()
  {
    Frame f;
    int budget = 200;
    while (budget-- > 0 && rx_buffer_->pop(f)) {
      if (!pubs_->dispatch(f)) {++dispatch_errors_;}
      else {++rx_frames_;}
    }
  }

  void report()
  {
    RCLCPP_INFO(
      get_logger(),
      "TX %lu 帧 (丢 %lu 替换 %lu 写错 %lu 队列 %zu) | "
      "RX %lu 帧 (CRC错 %lu 长度错 %lu 重同步 %lu 解码错 %lu 队列丢 %lu)",
      static_cast<unsigned long>(tx_frames_.load()),
      static_cast<unsigned long>(tx_buffer_->dropped()),
      static_cast<unsigned long>(tx_buffer_->replaced()),
      static_cast<unsigned long>(write_errors_.load()), tx_buffer_->depth(),
      static_cast<unsigned long>(rx_frames_.load()),
      static_cast<unsigned long>(crc_errors_.load()),
      static_cast<unsigned long>(len_errors_.load()),
      static_cast<unsigned long>(resync_bytes_.load()),
      static_cast<unsigned long>(dispatch_errors_.load()),
      static_cast<unsigned long>(rx_buffer_->dropped()));
  }

  // 配置
  SerialConfig serial_cfg_;
  ProtocolConfig protocol_cfg_;
  RouterConfig router_cfg_;
  std::map<uint8_t, SendPolicy> policies_;
  size_t tx_capacity_{200};
  size_t rx_capacity_{200};
  int executor_threads_{3};

  // 组件
  std::unique_ptr<SerialPort> port_;
  std::unique_ptr<ProtocolManager> protocol_;
  std::unique_ptr<TxBuffer> tx_buffer_;
  std::unique_ptr<RxBuffer> rx_buffer_;
  std::unique_ptr<SubscriberManager> subs_;
  std::unique_ptr<PublisherManager> pubs_;

  // 线程
  std::thread tx_thread_;
  std::thread rx_thread_;
  std::atomic<bool> running_{false};
  std::chrono::steady_clock::time_point last_open_try_{};
  rclcpp::TimerBase::SharedPtr open_timer_, rx_timer_, stat_timer_;

  // 统计
  std::atomic<uint64_t> tx_frames_{0}, tx_bytes_{0}, write_errors_{0};
  std::atomic<uint64_t> rx_frames_{0}, rx_bytes_{0}, crc_errors_{0};
  std::atomic<uint64_t> len_errors_{0}, resync_bytes_{0};
  std::atomic<uint64_t> dispatch_errors_{0}, reopen_count_{0};
  std::map<uint8_t, uint8_t> seq_;

public:
  int executor_threads() const {return executor_threads_;}
};

}  // namespace serial_driver

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  std::shared_ptr<serial_driver::SerialDriverNode> node;
  try {
    node = std::make_shared<serial_driver::SerialDriverNode>(options);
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
