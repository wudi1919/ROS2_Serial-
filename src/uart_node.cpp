// =============================================================================
// uart_node.cpp —— 下游串口节点（单文件）
//
// 只做一件事：把"已经打包好的数据"变成帧发出去，把收到的字节拆成帧发出去。
//   不感知业务话题、不感知消息类型、没有任何 Codec。
//
//   /packet_tx (PacketTx: id + payload) ──> 组帧 ──> 串口
//   /packet_rx (PacketRx: id + seq + payload) <── 拆帧 <── 串口
//
// 帧结构: SOF | VERSION | ID | SEQ | LEN | PAYLOAD | CRC
// =============================================================================

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

#include <yaml-cpp/yaml.h>

#include "ros2_universal_serial/msg/packet_rx.hpp"
#include "ros2_universal_serial/msg/packet_tx.hpp"

namespace usart
{

// =============================================================================
// 1. 类型
// =============================================================================

enum class CrcType : uint8_t {kNone = 0, kCrc8Atm = 1, kCrc16Modbus = 2, kCrc8Dallas = 3};
enum class CrcRange : uint8_t {kAll = 0, kPayload = 1};
enum class SendPolicy : uint8_t {kFifo = 0, kLatest = 1};

struct Frame
{
  uint8_t version{0};
  uint8_t id{0};
  uint8_t seq{0};
  std::vector<uint8_t> payload;
};

struct SerialConfig
{
  std::string device{"/dev/ttyUSB0"};
  int baudrate{115200};
  std::string parity{"none"};
  int stop_bits{1};
  std::string flow_control{"none"};
  double reconnect_interval{2.0};
};

struct ProtocolConfig
{
  uint8_t sof{0xAA};
  uint8_t version{0x01};
  CrcType crc_type{CrcType::kCrc8Atm};
  CrcRange crc_range{CrcRange::kAll};
  size_t max_payload{250};
};

struct TxRule
{
  uint8_t id{0};
  SendPolicy policy{SendPolicy::kFifo};
};

struct Config
{
  SerialConfig serial;
  ProtocolConfig protocol;
  std::vector<TxRule> tx_rules;      // 只用来决定每个 ID 的发送策略
  size_t tx_capacity{200};
  size_t rx_capacity{200};
  int executor_threads{3};

  SendPolicy policy_of(uint8_t id) const
  {
    for (const auto & r : tx_rules) {
      if (r.id == id) {return r.policy;}
    }
    return SendPolicy::kFifo;
  }
};

struct Stats
{
  std::atomic<uint64_t> tx_frames{0}, tx_dropped{0}, tx_replaced{0}, tx_bytes{0};
  std::atomic<uint64_t> rx_frames{0}, rx_bytes{0};
  std::atomic<uint64_t> rx_crc_errors{0}, rx_len_errors{0}, rx_resync{0};
  std::atomic<uint64_t> rx_queue_drops{0}, tx_write_errors{0}, reopen_count{0};
};

// =============================================================================
// 2. CRC
// =============================================================================

inline uint8_t crc8_atm(const uint8_t * d, size_t n)
{
  uint8_t c = 0x00;
  for (size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) {
      c = (c & 0x80) ? static_cast<uint8_t>((c << 1) ^ 0x07) : static_cast<uint8_t>(c << 1);
    }
  }
  return c;
}

inline uint8_t crc8_dallas(const uint8_t * d, size_t n)
{
  uint8_t c = 0x00;
  for (size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) {
      c = (c & 1) ? static_cast<uint8_t>((c >> 1) ^ 0x8C) : static_cast<uint8_t>(c >> 1);
    }
  }
  return c;
}

inline uint16_t crc16_modbus(const uint8_t * d, size_t n)
{
  uint16_t c = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    c ^= d[i];
    for (int b = 0; b < 8; ++b) {
      c = (c & 1) ? static_cast<uint16_t>((c >> 1) ^ 0xA001) : static_cast<uint16_t>(c >> 1);
    }
  }
  return c;
}

inline size_t crc_len(CrcType t)
{
  return (t == CrcType::kNone) ? 0 : ((t == CrcType::kCrc16Modbus) ? 2 : 1);
}

// =============================================================================
// 3. ProtocolManager —— 只管帧，不懂业务
// =============================================================================

class ProtocolManager
{
public:
  static constexpr size_t kHeader = 5;   // SOF VERSION ID SEQ LEN

  explicit ProtocolManager(const ProtocolConfig & cfg)
  : cfg_(cfg) {}

  std::vector<uint8_t> build(const Frame & f) const
  {
    std::vector<uint8_t> out;
    out.reserve(kHeader + f.payload.size() + 2);
    out.push_back(cfg_.sof);
    out.push_back(cfg_.version);
    out.push_back(f.id);
    out.push_back(f.seq);
    out.push_back(static_cast<uint8_t>(f.payload.size()));
    out.insert(out.end(), f.payload.begin(), f.payload.end());

    const uint8_t * base = (cfg_.crc_range == CrcRange::kPayload) ?
      f.payload.data() : out.data();
    const size_t n = (cfg_.crc_range == CrcRange::kPayload) ?
      f.payload.size() : out.size();

    switch (cfg_.crc_type) {
      case CrcType::kCrc8Atm: out.push_back(crc8_atm(base, n)); break;
      case CrcType::kCrc8Dallas: out.push_back(crc8_dallas(base, n)); break;
      case CrcType::kCrc16Modbus: {
          const uint16_t c = crc16_modbus(base, n);
          out.push_back(static_cast<uint8_t>(c & 0xFF));
          out.push_back(static_cast<uint8_t>(c >> 8));
          break;
        }
      default: break;
    }
    return out;
  }

  struct ParseResult
  {
    std::vector<Frame> frames;
    uint32_t crc_errors{0};
    uint32_t len_errors{0};
    uint32_t version_errors{0};
    uint32_t resync{0};
  };

  ParseResult feed(const uint8_t * data, size_t n)
  {
    ParseResult r;
    buf_.insert(buf_.end(), data, data + n);

    const size_t clen = crc_len(cfg_.crc_type);
    size_t i = 0;

    while (i + kHeader <= buf_.size()) {
      if (buf_[i] != cfg_.sof) {
        ++i;
        ++r.resync;
        continue;
      }
      if (buf_[i + 1] != cfg_.version) {
        ++r.version_errors;
        ++i;
        continue;
      }
      const size_t plen = buf_[i + 4];
      if (plen > cfg_.max_payload) {
        ++r.len_errors;
        ++i;
        continue;
      }
      const size_t total = kHeader + plen + clen;
      if (i + total > buf_.size()) {
        break;                                  // 半包，等更多字节
      }

      const size_t crc_off = i + kHeader + plen;
      const uint8_t * base = (cfg_.crc_range == CrcRange::kPayload) ?
        &buf_[i + kHeader] : &buf_[i];
      const size_t cn = (cfg_.crc_range == CrcRange::kPayload) ? plen : (crc_off - i);

      bool ok = true;
      if (cfg_.crc_type == CrcType::kCrc8Atm) {
        ok = (crc8_atm(base, cn) == buf_[crc_off]);
      } else if (cfg_.crc_type == CrcType::kCrc8Dallas) {
        ok = (crc8_dallas(base, cn) == buf_[crc_off]);
      } else if (cfg_.crc_type == CrcType::kCrc16Modbus) {
        const uint16_t want = static_cast<uint16_t>(buf_[crc_off]) |
          (static_cast<uint16_t>(buf_[crc_off + 1]) << 8);
        ok = (crc16_modbus(base, cn) == want);
      }
      if (!ok) {
        ++r.crc_errors;
        ++i;
        continue;
      }

      Frame f;
      f.version = buf_[i + 1];
      f.id = buf_[i + 2];
      f.seq = buf_[i + 3];
      f.payload.assign(buf_.begin() + static_cast<long>(i + kHeader),
        buf_.begin() + static_cast<long>(i + kHeader + plen));
      r.frames.push_back(std::move(f));
      i += total;
    }

    buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(i));
    return r;
  }

  void reset() {buf_.clear();}

private:
  ProtocolConfig cfg_;
  std::vector<uint8_t> buf_;
};

// =============================================================================
// 4. SerialTransport —— 只管串口
// =============================================================================

class SerialTransport
{
public:
  explicit SerialTransport(const SerialConfig & cfg)
  : cfg_(cfg) {}

  ~SerialTransport() {close();}

  bool open()
  {
    if (is_open()) {return true;}

    const int fd = ::open(cfg_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
      err_ = std::strerror(errno);
      return false;
    }
    if (!configure(fd)) {
      ::close(fd);
      return false;
    }
    fd_.store(fd);
    err_.clear();
    return true;
  }

  void close()
  {
    const int fd = fd_.exchange(-1);
    if (fd >= 0) {::close(fd);}
  }

  bool is_open() const {return fd_.load() >= 0;}

  const std::string & error() const {return err_;}

  // 非阻塞写：返回写入字节数，EAGAIN 返回 0
  ssize_t write(const uint8_t * d, size_t n)
  {
    const int fd = fd_.load();
    if (fd < 0) {return -1;}
    const ssize_t w = ::write(fd, d, n);
    if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {return 0;}
    return w;
  }

  // 带超时的读：返回字节数，0=超时，-1=关闭/错误
  ssize_t read(uint8_t * d, size_t n, int timeout_ms)
  {
    const int fd = fd_.load();
    if (fd < 0) {return -1;}
    struct pollfd pfd;
    pfd.fd = fd;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, timeout_ms);
    if (pr <= 0) {return 0;}
    const ssize_t r = ::read(fd, d, n);
    if (r < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {return 0;}
      return -1;
    }
    return r;
  }

private:
  bool configure(int fd)
  {
    struct termios tio {};
    if (tcgetattr(fd, &tio) != 0) {
      err_ = std::strerror(errno);
      return false;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    tio.c_cflag &= ~(PARENB | PARODD);
    if (cfg_.parity == "odd") {tio.c_cflag |= (PARENB | PARODD);}
    else if (cfg_.parity == "even") {tio.c_cflag |= PARENB;}
    if (cfg_.stop_bits == 2) {tio.c_cflag |= CSTOPB;} else {tio.c_cflag &= ~CSTOPB;}
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;

    speed_t sp = B115200;
    switch (cfg_.baudrate) {
      case 9600: sp = B9600; break;
      case 19200: sp = B19200; break;
      case 38400: sp = B38400; break;
      case 57600: sp = B57600; break;
      case 115200: sp = B115200; break;
      case 230400: sp = B230400; break;
      case 460800: sp = B460800; break;
      case 921600: sp = B921600; break;
      default: sp = B115200; break;
    }
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);

    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
      err_ = std::strerror(errno);
      return false;
    }
    return true;
  }

  SerialConfig cfg_;
  std::atomic<int> fd_{-1};
  std::string err_;
};

// =============================================================================
// 8. ThreadManager —— TX/RX 线程 + 队列
// =============================================================================

class ThreadManager
{
public:
  ThreadManager(SerialTransport & tr, ProtocolManager & proto, const Config & cfg, Stats & st)
  : transport_(tr), protocol_(proto), cfg_(cfg), stats_(st), running_(false)
  {}

  ~ThreadManager() {stop();}

  void set_rx_handler(std::function<void(const Frame &)> h) {rx_handler_ = std::move(h);}

  void start()
  {
    running_.store(true);
    tx_thread_ = std::thread([this]() {tx_loop();});
    rx_thread_ = std::thread([this]() {rx_loop();});
  }

  void stop()
  {
    if (!running_.exchange(false)) {return;}
    tx_cv_.notify_all();
    rx_cv_.notify_all();
    transport_.close();                     // 打断 RX 线程的 poll
    if (tx_thread_.joinable()) {tx_thread_.join();}
    if (rx_thread_.joinable()) {rx_thread_.join();}
  }

  bool push(const Frame & f)
  {
    std::unique_lock<std::mutex> lk(tx_mtx_);
    if (tx_queue_.size() >= cfg_.tx_capacity) {
      // 超限：优先按策略处理
      if (f.id != 0) {
        auto it = latest_idx_.find(f.id);
        if (cfg_.policy_of(f.id) == SendPolicy::kLatest && it != latest_idx_.end()) {
          tx_queue_[it->second] = f;
          ++stats_.tx_replaced;
          tx_cv_.notify_one();
          return true;
        }
      }
      ++stats_.tx_dropped;
      return false;
    }

    if (cfg_.policy_of(f.id) == SendPolicy::kLatest) {
      auto it = latest_idx_.find(f.id);
      if (it != latest_idx_.end()) {
        tx_queue_[it->second] = f;           // 原地替换，保序位置
        ++stats_.tx_replaced;
        tx_cv_.notify_one();
        return true;
      }
    }

    latest_idx_[f.id] = tx_queue_.size();
    tx_queue_.push_back(f);
    tx_cv_.notify_one();
    return true;
  }

  bool pop_rx(Frame & f)
  {
    std::lock_guard<std::mutex> lk(rx_mtx_);
    if (rx_queue_.empty()) {return false;}
    f = std::move(rx_queue_.front());
    rx_queue_.pop_front();
    return true;
  }

  size_t tx_depth()
  {
    std::lock_guard<std::mutex> lk(tx_mtx_);
    return tx_queue_.size();
  }

private:
  void tx_loop()
  {
    while (running_.load()) {
      Frame f;
      {
        std::unique_lock<std::mutex> lk(tx_mtx_);
        tx_cv_.wait(lk, [this]() {return !tx_queue_.empty() || !running_.load();});
        if (!running_.load()) {break;}
        f = std::move(tx_queue_.front());
        tx_queue_.pop_front();
        latest_idx_.clear();
        for (size_t i = 0; i < tx_queue_.size(); ++i) {
          latest_idx_[tx_queue_[i].id] = i;
        }
      }

      f.seq = seq_[f.id]++;                 // 每 ID 独立自增
      auto bytes = protocol_.build(f);
      size_t off = 0;
      while (off < bytes.size() && running_.load()) {
        const ssize_t n = transport_.write(bytes.data() + off, bytes.size() - off);
        if (n < 0) {
          ++stats_.tx_write_errors;
          break;
        }
        if (n == 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          continue;
        }
        off += static_cast<size_t>(n);
      }
      if (off == bytes.size()) {
        ++stats_.tx_frames;
        stats_.tx_bytes += bytes.size();
      }
    }
  }

  void rx_loop()
  {
    uint8_t buf[256];
    while (running_.load()) {
      const ssize_t n = transport_.read(buf, sizeof(buf), 100);
      if (n < 0) {
        if (!running_.load()) {break;}
        std::this_thread::sleep_for(std::chrono::milliseconds(20));   // 串口还没打开
        continue;
      }
      if (n == 0) {continue;}

      stats_.rx_bytes += static_cast<uint64_t>(n);
      auto r = protocol_.feed(buf, static_cast<size_t>(n));
      stats_.rx_crc_errors += r.crc_errors;
      stats_.rx_len_errors += r.len_errors;
      stats_.rx_resync += r.resync;

      for (auto & f : r.frames) {
        {
          std::lock_guard<std::mutex> lk(rx_mtx_);
          if (rx_queue_.size() >= cfg_.rx_capacity) {
            rx_queue_.pop_front();
            ++stats_.rx_queue_drops;
          }
          rx_queue_.push_back(f);
        }
        rx_cv_.notify_one();
      }
    }
  }

  SerialTransport & transport_;
  ProtocolManager & protocol_;
  const Config & cfg_;
  Stats & stats_;
  std::atomic<bool> running_;

  std::mutex tx_mtx_;
  std::condition_variable tx_cv_;
  std::deque<Frame> tx_queue_;
  std::unordered_map<uint8_t, size_t> latest_idx_;

  std::mutex rx_mtx_;
  std::condition_variable rx_cv_;
  std::deque<Frame> rx_queue_;

  std::function<void(const Frame &)> rx_handler_;
  std::map<uint8_t, uint8_t> seq_;
  std::thread tx_thread_, rx_thread_;
};


// =============================================================================
// 9. ConfigManager（只解析串口 / 协议 / 队列 / 发送策略）
// =============================================================================

class ConfigManager
{
public:
  static bool load_file(const std::string & path, Config & cfg, std::string & err)
  {
    try {
      return parse(YAML::LoadFile(path), cfg, err);
    } catch (const std::exception & e) {
      err = std::string("读取 YAML 失败: ") + e.what();
      return false;
    }
  }

  static bool parse(const YAML::Node & root, Config & cfg, std::string & err)
  {
    const YAML::Node u = root["uart"] ? root["uart"] : root;
    if (!u) {err = "缺少顶层 uart 节点"; return false;}

    if (auto s = u["serial"]) {
      if (s["device"]) {cfg.serial.device = s["device"].as<std::string>();}
      if (s["baudrate"]) {cfg.serial.baudrate = s["baudrate"].as<int>();}
      if (s["parity"]) {cfg.serial.parity = s["parity"].as<std::string>();}
      if (s["stop_bits"]) {cfg.serial.stop_bits = s["stop_bits"].as<int>();}
      if (s["flow_control"]) {cfg.serial.flow_control = s["flow_control"].as<std::string>();}
      if (s["reconnect_interval"]) {
        cfg.serial.reconnect_interval = s["reconnect_interval"].as<double>();
      }
    }

    if (auto p = u["protocol"]) {
      if (p["sof"]) {cfg.protocol.sof = static_cast<uint8_t>(p["sof"].as<int>());}
      if (p["version"]) {cfg.protocol.version = static_cast<uint8_t>(p["version"].as<int>());}
      if (p["max_payload"]) {cfg.protocol.max_payload = p["max_payload"].as<size_t>();}
      if (auto c = p["crc"]) {
        const std::string t = c["type"] ? c["type"].as<std::string>() : "crc8_atm";
        if (t == "none") {cfg.protocol.crc_type = CrcType::kNone;}
        else if (t == "crc8_atm") {cfg.protocol.crc_type = CrcType::kCrc8Atm;}
        else if (t == "crc16_modbus") {cfg.protocol.crc_type = CrcType::kCrc16Modbus;}
        else if (t == "crc8_dallas") {cfg.protocol.crc_type = CrcType::kCrc8Dallas;}
        else {err = "crc.type=" + t + " 只支持 none/crc8_atm/crc16_modbus/crc8_dallas"; return false;}
        const std::string rg = c["range"] ? c["range"].as<std::string>() : "all";
        if (rg == "payload") {cfg.protocol.crc_range = CrcRange::kPayload;}
        else if (rg != "all") {err = "crc.range=" + rg + " 只支持 all/payload"; return false;}
      }
    }

    if (auto q = u["queues"]) {
      if (q["tx_capacity"]) {cfg.tx_capacity = q["tx_capacity"].as<size_t>();}
      if (q["rx_capacity"]) {cfg.rx_capacity = q["rx_capacity"].as<size_t>();}
    }
    if (auto t = u["threads"]) {
      if (t["executor"]) {cfg.executor_threads = t["executor"].as<int>();}
    }

    // tx_policies: 每个 ID 的发送策略（可选）
    if (auto tp = u["tx_policies"]) {
      for (const auto & item : tp) {
        TxRule r;
        r.id = static_cast<uint8_t>(item["id"].as<int>());
        const std::string pol = item["policy"] ? item["policy"].as<std::string>() : "fifo";
        if (pol == "latest") {r.policy = SendPolicy::kLatest;}
        else if (pol != "fifo") {
          err = "tx_policies policy=" + pol + " 只支持 fifo/latest";
          return false;
        }
        cfg.tx_rules.push_back(r);
      }
    }

    return validate(cfg, err);
  }

  static bool validate(const Config & cfg, std::string & err)
  {
    if (cfg.tx_capacity == 0) {err = "queues.tx_capacity 必须 > 0"; return false;}
    if (cfg.rx_capacity == 0) {err = "queues.rx_capacity 必须 > 0"; return false;}
    if (cfg.executor_threads < 1) {err = "threads.executor 必须 >= 1"; return false;}
    if (cfg.protocol.max_payload == 0 || cfg.protocol.max_payload > 255) {
      err = "protocol.max_payload 必须在 1~255";
      return false;
    }
    return true;
  }
};

// =============================================================================
// 10. UartNode
// =============================================================================

using PacketTx = ros2_universal_serial::msg::PacketTx;
using PacketRx = ros2_universal_serial::msg::PacketRx;

class UartNode : public rclcpp::Node
{
public:
  explicit UartNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("uart_node", options)
  {
    const std::string cfg_file = get_parameter_or<std::string>("config_file", "");
    std::string err;
    if (cfg_file.empty() || !ConfigManager::load_file(cfg_file, cfg_, err)) {
      if (cfg_file.empty()) {err = "必须通过参数 config_file 指定 YAML";}
      RCLCPP_FATAL(get_logger(), "配置加载失败: %s", err.c_str());
      throw std::runtime_error(err);
    }

    // 允许命令行覆盖串口参数（未给则用 YAML）
    for (const auto & name : list_parameters({}, 0).names) {
      if (name == "device") {
        cfg_.serial.device = get_parameter("device").as_string();
      } else if (name == "baudrate") {
        cfg_.serial.baudrate = static_cast<int>(get_parameter("baudrate").as_int());
      }
    }

    transport_ = std::make_unique<SerialTransport>(cfg_.serial);
    protocol_ = std::make_unique<ProtocolManager>(cfg_.protocol);
    threads_ = std::make_unique<ThreadManager>(*transport_, *protocol_, cfg_, stats_);

    rx_pub_ = create_publisher<PacketRx>("packet_rx", 100);
    tx_sub_ = create_subscription<PacketTx>(
      "packet_tx", 100, [this](PacketTx::SharedPtr m) {on_tx(*m);});

    RCLCPP_INFO(
      get_logger(), "uart_node 启动（只做串口）| SOF=0x%02X VER=0x%02X CRC=%d range=%s",
      cfg_.protocol.sof, cfg_.protocol.version,
      static_cast<int>(cfg_.protocol.crc_type),
      cfg_.protocol.crc_range == CrcRange::kPayload ? "payload" : "all");

    last_open_try_ = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    try_open();
    open_timer_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() {try_open();});
    rx_timer_ = create_wall_timer(
      std::chrono::milliseconds(1), [this]() {drain_rx();});
    stat_timer_ = create_wall_timer(
      std::chrono::seconds(1), [this]() {report();});

    threads_->start();
  }

  ~UartNode() override
  {
    if (threads_) {threads_->stop();}
  }

  const Config & config() const {return cfg_;}

private:
  void on_tx(const PacketTx & m)
  {
    if (m.payload.size() > cfg_.protocol.max_payload) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "ID=0x%02X payload %zu 超过上限 %zu",
        m.id, m.payload.size(), cfg_.protocol.max_payload);
      return;
    }
    Frame f;
    f.version = cfg_.protocol.version;
    f.id = m.id;
    f.payload = m.payload;                 // 已经是打包好的字节，原样上帧
    threads_->push(f);
  }

  void try_open()
  {
    if (transport_->is_open()) {return;}
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_open_try_).count() <
      cfg_.serial.reconnect_interval)
    {
      return;
    }
    last_open_try_ = now;
    if (transport_->open()) {
      ++stats_.reopen_count;
      RCLCPP_INFO(
        get_logger(), "串口已打开: %s @ %d", cfg_.serial.device.c_str(),
        cfg_.serial.baudrate);
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "打开 %s 失败: %s",
        cfg_.serial.device.c_str(), transport_->error().c_str());
    }
  }

  void drain_rx()
  {
    Frame f;
    int budget = 200;
    while (budget-- > 0 && threads_->pop_rx(f)) {
      PacketRx out;
      out.id = f.id;
      out.seq = f.seq;
      out.payload = f.payload;
      rx_pub_->publish(out);
      ++stats_.rx_frames;
    }
  }

  void report()
  {
    RCLCPP_INFO(
      get_logger(),
      "TX %lu 帧 (丢 %lu 替换 %lu 写错 %lu 队列 %zu) | "
      "RX %lu 帧 (CRC错 %lu 长度错 %lu 重同步 %lu 队列丢 %lu)",
      static_cast<unsigned long>(stats_.tx_frames.load()),
      static_cast<unsigned long>(stats_.tx_dropped.load()),
      static_cast<unsigned long>(stats_.tx_replaced.load()),
      static_cast<unsigned long>(stats_.tx_write_errors.load()),
      threads_->tx_depth(),
      static_cast<unsigned long>(stats_.rx_frames.load()),
      static_cast<unsigned long>(stats_.rx_crc_errors.load()),
      static_cast<unsigned long>(stats_.rx_len_errors.load()),
      static_cast<unsigned long>(stats_.rx_resync.load()),
      static_cast<unsigned long>(stats_.rx_queue_drops.load()));
  }

  Config cfg_;
  Stats stats_;
  std::unique_ptr<SerialTransport> transport_;
  std::unique_ptr<ProtocolManager> protocol_;
  std::unique_ptr<ThreadManager> threads_;
  rclcpp::Publisher<PacketRx>::SharedPtr rx_pub_;
  rclcpp::Subscription<PacketTx>::SharedPtr tx_sub_;
  std::chrono::steady_clock::time_point last_open_try_{};
  rclcpp::TimerBase::SharedPtr open_timer_, rx_timer_, stat_timer_;
};

}  // namespace usart

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  std::shared_ptr<usart::UartNode> node;
  try {
    node = std::make_shared<usart::UartNode>(options);
  } catch (const std::exception & e) {
    fprintf(stderr, "启动失败: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }

  const int n = node->config().executor_threads;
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
