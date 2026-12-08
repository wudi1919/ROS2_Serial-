// =============================================================================
// codec_node.cpp —— 上游业务节点（单文件）
//
// 只做一件事：业务话题 <-> payload 字节，用 Codec 编解码。
//   不碰串口、不碰帧头、不碰 CRC。
//
//   业务话题 (如 /cmd_vel) ──codec.encode──> /packet_tx (id + payload)
//   业务话题 (如 /telemetry) <─codec.decode── /packet_rx (id + seq + payload)
// =============================================================================

#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <yaml-cpp/yaml.h>

#include "ros2_universal_serial/msg/packet_rx.hpp"
#include "ros2_universal_serial/msg/packet_tx.hpp"

namespace usart
{

// =============================================================================
// 1. Codec 接口（类型擦除）
// =============================================================================

class Codec
{
public:
  virtual ~Codec() = default;
  virtual const char * name() const = 0;

  virtual std::vector<uint8_t> encode(const std::shared_ptr<const void> & msg) = 0;
  virtual std::shared_ptr<void> decode(const std::vector<uint8_t> & payload) = 0;

  virtual rclcpp::SubscriptionBase::SharedPtr subscribe(
    rclcpp::Node & node, const std::string & topic, size_t qos,
    std::function<void(const std::shared_ptr<const void> &)> on_msg) = 0;

  virtual rclcpp::PublisherBase::SharedPtr advertise(
    rclcpp::Node & node, const std::string & topic, size_t qos) = 0;

  virtual void publish(
    const rclcpp::PublisherBase::SharedPtr & pub,
    const std::shared_ptr<const void> & msg) = 0;
};

template<typename MsgT>
class TypedCodec : public Codec
{
public:
  std::vector<uint8_t> encode(const std::shared_ptr<const void> & m) override
  {
    return pack(*std::static_pointer_cast<const MsgT>(m));
  }

  std::shared_ptr<void> decode(const std::vector<uint8_t> & p) override
  {
    auto msg = std::make_shared<MsgT>();
    if (!unpack(p, *msg)) {return nullptr;}
    return msg;
  }

  rclcpp::SubscriptionBase::SharedPtr subscribe(
    rclcpp::Node & node, const std::string & topic, size_t qos,
    std::function<void(const std::shared_ptr<const void> &)> cb) override
  {
    return node.create_subscription<MsgT>(
      topic, qos,
      [cb](typename MsgT::ConstSharedPtr m) {
        cb(std::static_pointer_cast<const void>(m));
      });
  }

  rclcpp::PublisherBase::SharedPtr advertise(
    rclcpp::Node & node, const std::string & topic, size_t qos) override
  {
    return node.create_publisher<MsgT>(topic, qos);
  }

  void publish(
    const rclcpp::PublisherBase::SharedPtr & pub,
    const std::shared_ptr<const void> & msg) override
  {
    auto p = std::dynamic_pointer_cast<rclcpp::Publisher<MsgT>>(pub);
    if (p) {p->publish(*std::static_pointer_cast<const MsgT>(msg));}
  }

protected:
  virtual std::vector<uint8_t> pack(const MsgT & m) = 0;
  virtual bool unpack(const std::vector<uint8_t> & p, MsgT & m) = 0;
};

class CodecRegistry
{
public:
  using Factory = std::function<std::shared_ptr<Codec>()>;

  static CodecRegistry & instance()
  {
    static CodecRegistry inst;
    return inst;
  }

  void add(const std::string & name, Factory f) {makers_[name] = std::move(f);}

  std::shared_ptr<Codec> create(const std::string & name) const
  {
    auto it = makers_.find(name);
    return (it == makers_.end()) ? nullptr : it->second();
  }

  bool has(const std::string & name) const {return makers_.count(name) > 0;}

  std::vector<std::string> names() const
  {
    std::vector<std::string> out;
    for (const auto & kv : makers_) {out.push_back(kv.first);}
    return out;
  }

private:
  std::map<std::string, Factory> makers_;
};

// =============================================================================
// 2. 字节工具（显式逐字段，不依赖 struct 布局）
// =============================================================================

inline void put_f32_le(std::vector<uint8_t> & out, float v)
{
  uint32_t u;
  std::memcpy(&u, &v, sizeof(u));
  out.push_back(static_cast<uint8_t>(u & 0xFF));
  out.push_back(static_cast<uint8_t>((u >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>((u >> 16) & 0xFF));
  out.push_back(static_cast<uint8_t>((u >> 24) & 0xFF));
}

inline float get_f32_le(const std::vector<uint8_t> & p, size_t off)
{
  const uint32_t u = static_cast<uint32_t>(p[off]) |
    (static_cast<uint32_t>(p[off + 1]) << 8) |
    (static_cast<uint32_t>(p[off + 2]) << 16) |
    (static_cast<uint32_t>(p[off + 3]) << 24);
  float f;
  std::memcpy(&f, &u, sizeof(f));
  return f;
}

// =============================================================================
// 3. 示例 Codec
// =============================================================================

class TwistCodec : public TypedCodec<geometry_msgs::msg::Twist>
{
public:
  const char * name() const override {return "TwistCodec";}

protected:
  std::vector<uint8_t> pack(const geometry_msgs::msg::Twist & m) override
  {
    std::vector<uint8_t> out;
    out.reserve(12);
    put_f32_le(out, static_cast<float>(m.linear.x));
    put_f32_le(out, static_cast<float>(m.linear.y));
    put_f32_le(out, static_cast<float>(m.angular.z));
    return out;
  }

  bool unpack(const std::vector<uint8_t> & p, geometry_msgs::msg::Twist & m) override
  {
    if (p.size() != 12) {return false;}
    m.linear.x = get_f32_le(p, 0);
    m.linear.y = get_f32_le(p, 4);
    m.angular.z = get_f32_le(p, 8);
    return true;
  }
};

class BytesCodec : public TypedCodec<std_msgs::msg::UInt8MultiArray>
{
public:
  const char * name() const override {return "BytesCodec";}

protected:
  std::vector<uint8_t> pack(const std_msgs::msg::UInt8MultiArray & m) override
  {
    return m.data;
  }

  bool unpack(const std::vector<uint8_t> & p, std_msgs::msg::UInt8MultiArray & m) override
  {
    m.data = p;
    return true;
  }
};

[[maybe_unused]] static const bool g_reg_twist =
  (CodecRegistry::instance().add("TwistCodec", [] {return std::make_shared<TwistCodec>();}), true);
[[maybe_unused]] static const bool g_reg_bytes =
  (CodecRegistry::instance().add("BytesCodec", [] {return std::make_shared<BytesCodec>();}), true);

// =============================================================================
// 4. 配置
// =============================================================================

enum class Direction : uint8_t {kTx = 0, kRx = 1};

struct PacketConfig
{
  std::string name;
  uint8_t id{0};
  Direction direction{Direction::kRx};
  std::string topic;
  std::string codec;
  size_t qos_depth{10};
};

struct Config
{
  std::vector<PacketConfig> packets;
};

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
    auto pk = u["packets"];
    if (!pk || !pk.IsSequence()) {err = "packets 必须是列表"; return false;}

    std::map<int, std::string> ids;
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

      if (ids.count(p.id)) {
        err = "packet id " + std::to_string(p.id) + " 重复：" + ids[p.id] + " 与 " + p.name;
        return false;
      }
      ids[p.id] = p.name;

      if (!CodecRegistry::instance().has(p.codec)) {
        std::string avail;
        for (const auto & n : CodecRegistry::instance().names()) {avail += n + " ";}
        err = "codec \"" + p.codec + "\" 未注册，已注册：" + avail;
        return false;
      }
      cfg.packets.push_back(std::move(p));
    }
    return true;
  }
};

// =============================================================================
// 5. CodecNode
// =============================================================================

using PacketTx = ros2_universal_serial::msg::PacketTx;
using PacketRx = ros2_universal_serial::msg::PacketRx;

class CodecNode : public rclcpp::Node
{
public:
  explicit CodecNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("codec_node", options)
  {
    const std::string cfg_file = get_parameter_or<std::string>("config_file", "");
    std::string err;
    if (cfg_file.empty() || !ConfigManager::load_file(cfg_file, cfg_, err)) {
      if (cfg_file.empty()) {err = "必须通过参数 config_file 指定 YAML";}
      RCLCPP_FATAL(get_logger(), "配置加载失败: %s", err.c_str());
      throw std::runtime_error(err);
    }

    tx_pub_ = create_publisher<PacketTx>("packet_tx", 100);
    rx_sub_ = create_subscription<PacketRx>(
      "packet_rx", 100, [this](PacketRx::SharedPtr m) {on_rx(*m);});

    for (const auto & p : cfg_.packets) {
      auto codec = CodecRegistry::instance().create(p.codec);
      if (!codec) {
        RCLCPP_ERROR(get_logger(), "创建 codec %s 失败", p.codec.c_str());
        continue;
      }
      Route r;
      r.cfg = p;
      r.codec = codec;

      if (p.direction == Direction::kTx) {
        // 业务话题 -> 编码 -> /packet_tx
        r.sub = codec->subscribe(
          *this, p.topic, p.qos_depth,
          [this, id = p.id, codec](const std::shared_ptr<const void> & msg) {
            PacketTx out;
            out.id = id;
            out.payload = codec->encode(msg);
            tx_pub_->publish(out);
          });
      } else {
        r.pub = codec->advertise(*this, p.topic, p.qos_depth);
      }
      routes_[p.id] = std::move(r);
      ++rx_by_id_[p.id];
    }

    RCLCPP_INFO(get_logger(), "codec_node 启动: %zu 个包", cfg_.packets.size());
    for (const auto & p : cfg_.packets) {
      RCLCPP_INFO(
        get_logger(), "  %s ID=0x%02X %-10s %-12s -> %s",
        p.direction == Direction::kTx ? "TX" : "RX", p.id, p.name.c_str(),
        p.codec.c_str(), p.topic.c_str());
    }
  }

private:
  struct Route
  {
    PacketConfig cfg;
    std::shared_ptr<Codec> codec;
    rclcpp::PublisherBase::SharedPtr pub;
    rclcpp::SubscriptionBase::SharedPtr sub;
  };

  void on_rx(const PacketRx & m)
  {
    auto it = routes_.find(m.id);
    if (it == routes_.end() || it->second.cfg.direction != Direction::kRx) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "收到未配置/非接收方向的 ID=0x%02X", m.id);
      return;
    }
    auto msg = it->second.codec->decode(m.payload);
    if (!msg) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "ID=0x%02X 解码失败（%zu 字节）",
        m.id, m.payload.size());
      return;
    }
    it->second.codec->publish(it->second.pub, msg);
  }

  Config cfg_;
  std::map<uint8_t, Route> routes_;
  std::map<uint8_t, int> rx_by_id_;
  rclcpp::Publisher<PacketTx>::SharedPtr tx_pub_;
  rclcpp::Subscription<PacketRx>::SharedPtr rx_sub_;
};

}  // namespace usart

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  try {
    rclcpp::spin(std::make_shared<usart::CodecNode>(options));
  } catch (const std::exception & e) {
    fprintf(stderr, "启动失败: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
