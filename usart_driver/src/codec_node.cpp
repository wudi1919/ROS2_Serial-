// =============================================================================
// codec_node.cpp —— 上游业务节点
//
// 只做：业务话题 <-> payload 字节。不碰串口、不碰帧头、不碰 CRC。
//
//   业务话题 ──codec.encode──> /packet_tx
//   业务话题 <─codec.decode── /packet_rx
// =============================================================================

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include "usart_codec/builtin_codecs.hpp"
#include "usart_codec/codec_base.hpp"
#include "usart_codec/codec_registry.hpp"
#include "usart_interfaces/msg/packet_rx.hpp"
#include "usart_interfaces/msg/packet_tx.hpp"

namespace usart_driver
{

using PacketTx = usart_interfaces::msg::PacketTx;
using PacketRx = usart_interfaces::msg::PacketRx;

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

class CodecNode : public rclcpp::Node
{
public:
  explicit CodecNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("codec_node", options)
  {
    const std::string path = get_parameter_or<std::string>("config_file", "");
    std::string err;
    if (path.empty() || !load_config(path, err)) {
      if (path.empty()) {err = "必须通过参数 config_file 指定 YAML";}
      RCLCPP_FATAL(get_logger(), "配置加载失败: %s", err.c_str());
      throw std::runtime_error(err);
    }

    usart_codec::ensure_builtin_registered();     // 确保内置 Codec 已注册

    tx_pub_ = create_publisher<PacketTx>("packet_tx", 100);
    rx_sub_ = create_subscription<PacketRx>(
      "packet_rx", 100, [this](PacketRx::SharedPtr m) {on_rx(*m);});

    size_t n_tx = 0;
    size_t n_rx = 0;
    for (const auto & p : packets_) {
      auto codec = usart_codec::CodecRegistry::instance().create(p.codec);
      if (!codec) {continue;}

      Route r;
      r.cfg = p;
      r.codec = codec;

      if (p.direction == Direction::kTx) {
        r.sub = codec->subscribe(
          *this, p.topic, p.qos_depth,
          [this, id = p.id, codec](const std::shared_ptr<const void> & msg) {
            PacketTx out;
            out.id = id;
            out.payload = codec->encode(msg);
            tx_pub_->publish(out);
            ++tx_frames_;
          });
        ++n_tx;
      } else {
        r.pub = codec->advertise(*this, p.topic, p.qos_depth);
        ++n_rx;
      }
      if (p.direction == Direction::kTx) {
        tx_routes_[p.id] = std::move(r);
      } else {
        rx_routes_[p.id] = std::move(r);
      }
    }

    stat_timer_ = create_wall_timer(
      std::chrono::seconds(1), [this]() {report();});

    RCLCPP_INFO(get_logger(), "codec_node 启动: %zu TX 包, %zu RX 包", n_tx, n_rx);
    for (const auto & p : packets_) {
      RCLCPP_INFO(
        get_logger(), "  %s ID=0x%02X %-12s %-12s -> %s",
        p.direction == Direction::kTx ? "TX" : "RX", p.id, p.name.c_str(),
        p.codec.c_str(), p.topic.c_str());
    }
  }

private:
  struct Route
  {
    PacketConfig cfg;
    std::shared_ptr<usart_codec::Codec> codec;
    rclcpp::PublisherBase::SharedPtr pub;
    rclcpp::SubscriptionBase::SharedPtr sub;
  };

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
    auto pk = u["packets"];
    if (!pk || !pk.IsSequence()) {err = "packets 必须是列表"; return false;}

    std::map<int, std::string> tx_ids;      // TX 方向 ID
    std::map<int, std::string> rx_ids;      // RX 方向 ID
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
      else {
        err = "packet " + p.name + ".direction=" + dir + " 只支持 tx/rx";
        return false;
      }
      if (item["qos_depth"]) {p.qos_depth = item["qos_depth"].as<size_t>();}
      if (p.qos_depth < 1 || p.qos_depth > 1000) {
        err = "packet " + p.name + ".qos_depth=" + std::to_string(p.qos_depth) +
          " 超出范围 [1, 1000]";
        return false;
      }
      if (p.topic.empty() || p.topic[0] != '/') {
        err = "packet " + p.name + ".topic=\"" + p.topic +
          "\" 必须是以 / 开头的绝对话题名";
        return false;
      }
      if (p.name.empty()) {
        err = "packet name 不能为空";
        return false;
      }

      auto & ids = (p.direction == Direction::kTx) ? tx_ids : rx_ids;
      if (ids.count(p.id)) {
        err = "packet id " + std::to_string(p.id) + " 在同一方向重复：" +
          ids[p.id] + " 与 " + p.name;
        return false;
      }
      ids[p.id] = p.name;

      if (!usart_codec::CodecRegistry::instance().has(p.codec)) {
        std::string avail;
        for (const auto & n : usart_codec::CodecRegistry::instance().names()) {
          avail += n + " ";
        }
        err = "codec \"" + p.codec + "\" 未注册，已注册：" + avail;
        return false;
      }
      packets_.push_back(std::move(p));
    }
    return true;
  }

  void report()
  {
    const uint64_t tx = tx_frames_.load();
    const uint64_t rx = rx_frames_.load();
    const uint64_t unk = rx_unknown_id_.load();
    const uint64_t dec = rx_decode_errors_.load();
    if (tx == 0 && rx == 0 && unk == 0 && dec == 0) {return;}    // 静默时不刷屏

    RCLCPP_INFO(
      get_logger(),
      "TX %lu 帧 (编码失败 %lu) | RX %lu 帧 (未知ID %lu 解码失败 %lu)",
      static_cast<unsigned long>(tx),
      static_cast<unsigned long>(tx_encode_errors_.load()),
      static_cast<unsigned long>(rx),
      static_cast<unsigned long>(unk),
      static_cast<unsigned long>(dec));
  }

  void on_rx(const PacketRx & m)
  {
    auto it = rx_routes_.find(m.id);
    if (it == rx_routes_.end()) {
      ++rx_unknown_id_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "收到未配置的 ID=0x%02X（%zu 字节）",
        m.id, m.payload.size());
      return;
    }
    auto msg = it->second.codec->decode(m.payload);
    if (!msg) {
      ++rx_decode_errors_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "ID=0x%02X 解码失败（%zu 字节）",
        m.id, m.payload.size());
      return;
    }
    it->second.codec->publish(it->second.pub, msg);
    ++rx_frames_;
  }

  std::vector<PacketConfig> packets_;
  rclcpp::TimerBase::SharedPtr stat_timer_;
  std::atomic<uint64_t> tx_frames_{0}, tx_encode_errors_{0};
  std::atomic<uint64_t> rx_frames_{0}, rx_unknown_id_{0}, rx_decode_errors_{0};
  std::map<uint8_t, Route> tx_routes_;      // 发送方向：话题 -> 串口
  std::map<uint8_t, Route> rx_routes_;      // 接收方向：串口 -> 话题
  rclcpp::Publisher<PacketTx>::SharedPtr tx_pub_;
  rclcpp::Subscription<PacketRx>::SharedPtr rx_sub_;
};

}  // namespace usart_driver

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  try {
    rclcpp::spin(std::make_shared<usart_driver::CodecNode>(options));
  } catch (const std::exception & e) {
    fprintf(stderr, "启动失败: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
