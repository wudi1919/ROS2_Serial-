// =============================================================================
// pack_node.cpp  ——  业务层（话题 <-> payload，不懂串口）
//
//   业务话题 (UInt8MultiArray) ──打包──> /message_tx (MessageTx)
//   业务话题 (UInt8MultiArray) <──解包── /message_rx (MessageRx)
//
// payload 长度自动：直接用话题消息的实际字节数，不写死。
// 串口、帧格式、CRC、序列号都在 serial_node 里。
// =============================================================================

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "ros2_universal_serial/msg/message_rx.hpp"
#include "ros2_universal_serial/msg/message_tx.hpp"
#include "ros2_universal_serial/usart.hpp"

using Bytes = std_msgs::msg::UInt8MultiArray;
using MessageTx = ros2_universal_serial::msg::MessageTx;
using MessageRx = ros2_universal_serial::msg::MessageRx;

namespace
{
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

class PackNode : public rclcpp::Node
{
public:
  explicit PackNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("pack_node", options)
  {
    const size_t qos = static_cast<size_t>(get_parameter_or<int>("tx_qos_depth", 100));

    tx_pub_ = create_publisher<MessageTx>("message_tx", 100);
    rclcpp::QoS tx_qos{rclcpp::KeepLast(qos)};
    tx_qos.reliable();

    rx_sub_ = create_subscription<MessageRx>(
      "message_rx", 100,
      [this](MessageRx::SharedPtr m) {on_rx(*m);});

    load_packets(tx_qos);
  }

private:
  struct TxPack
  {
    std::string name;
    std::string topic;
    usart::Header head;
    uint8_t crc_type{2};
    uint8_t crc_range{0};
    rclcpp::Subscription<Bytes>::SharedPtr sub;
  };

  struct RxPack
  {
    std::string name;
    std::string topic;
    usart::Header head;
    rclcpp::Publisher<Bytes>::SharedPtr pub;
  };

  bool field_u8(const std::map<std::string, rclcpp::Parameter> & f,
    const std::string & key, uint8_t & out, const std::string & who,
    uint8_t def)
  {
    auto it = f.find(key);
    if (it == f.end()) {out = def; return true;}      // 可选
    if (it->second.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
      RCLCPP_ERROR(get_logger(), "%s.%s 必须是整数", who.c_str(), key.c_str());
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

  std::string field_str(const std::map<std::string, rclcpp::Parameter> & f,
    const std::string & key, const std::string & who)
  {
    auto it = f.find(key);
    if (it == f.end() ||
      it->second.get_type() != rclcpp::ParameterType::PARAMETER_STRING)
    {
      RCLCPP_ERROR(get_logger(), "%s 缺少字符串字段 %s，跳过", who.c_str(), key.c_str());
      return {};
    }
    return it->second.as_string();
  }

  void load_packets(rclcpp::QoS qos)
  {
    const auto res = list_parameters({"packets"}, 10);
    std::map<std::string, std::map<std::string, rclcpp::Parameter>> groups;
    for (const auto & name : res.names) {
      auto p = split_dot(name);              // packets.tx.<name>.<field>
      if (p.size() != 4 || p[0] != "packets") {continue;}
      groups[p[1] + "." + p[2]][p[3]] = get_parameter(name);
    }

    std::map<usart::Header, std::string> used;

    for (auto & [full, f] : groups) {
      auto p = split_dot(full);              // tx.cmd
      const std::string dir = p[0];
      const std::string who = "packets." + full;
      uint8_t h1 = 0, h2 = 0, ct = 2, cr = 0;
      if (!field_u8(f, "head1", h1, who, 0)) {continue;}
      if (!field_u8(f, "head2", h2, who, 0)) {continue;}
      if (!field_u8(f, "crc_type", ct, who, 2)) {continue;}
      // crc_range 是字符串：all / payload
      auto it_cr = f.find("crc_range");
      if (it_cr != f.end()) {
        if (it_cr->second.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
          RCLCPP_ERROR(get_logger(), "%s.crc_range 必须是 all 或 payload", who.c_str());
          continue;
        }
        const auto v = it_cr->second.as_string();
        if (v == "payload") {cr = 1;}
        else if (v != "all") {
          RCLCPP_ERROR(get_logger(), "%s.crc_range=%s 只支持 all/payload",
            who.c_str(), v.c_str());
          continue;
        }
      }
      const std::string topic = field_str(f, "topic", who);
      if (topic.empty()) {continue;}

      const usart::Header h{h1, h2};
      if (used.count(h)) {
        RCLCPP_ERROR(get_logger(), "%s 帧头 %02X %02X 与 %s 重复，跳过",
          who.c_str(), h1, h2, used[h].c_str());
        continue;
      }
      used[h] = who;

      if (dir == "tx") {
        const size_t idx = tx_packs_.size();
        TxPack pk;
        pk.name = p[1];
        pk.topic = topic;
        pk.head = h;
        pk.crc_type = ct;
        pk.crc_range = cr;
        pk.sub = create_subscription<Bytes>(
          topic, qos,
          [this, idx](Bytes::SharedPtr m) {on_tx(idx, *m);});
        tx_packs_.push_back(std::move(pk));
      } else if (dir == "rx") {
        RxPack pk;
        pk.name = p[1];
        pk.topic = topic;
        pk.head = h;
        pk.pub = create_publisher<Bytes>(topic, 10);
        rx_packs_.push_back(std::move(pk));
      } else {
        RCLCPP_ERROR(get_logger(), "%s 方向 %s 无效", who.c_str(), dir.c_str());
      }
    }

    for (auto & pk : rx_packs_) {rx_by_head_[pk.head] = &pk;}

    RCLCPP_INFO(get_logger(), "pack_node 启动: %zu 个 TX 话题, %zu 个 RX 话题",
      tx_packs_.size(), rx_packs_.size());
    for (const auto & pk : tx_packs_) {
      RCLCPP_INFO(get_logger(), "  TX %02X %02X %-10s -> %s",
        pk.head.first, pk.head.second, pk.name.c_str(), pk.topic.c_str());
    }
    for (const auto & pk : rx_packs_) {
      RCLCPP_INFO(get_logger(), "  RX %02X %02X %-10s -> %s",
        pk.head.first, pk.head.second, pk.name.c_str(), pk.topic.c_str());
    }
  }

  // 业务话题 -> MessageTx（payload 长度 = 消息实际长度）
  void on_tx(size_t idx, const Bytes & m)
  {
    if (idx >= tx_packs_.size()) {return;}
    const auto & pk = tx_packs_[idx];
    if (m.data.size() > 250) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "%s payload %zu 超过 250，丢弃",
        pk.name.c_str(), m.data.size());
      return;
    }
    MessageTx out;
    out.head1 = pk.head.first;
    out.head2 = pk.head.second;
    out.crc_type = pk.crc_type;
    out.crc_range = pk.crc_range;
    out.big_endian = false;
    out.payload = m.data;
    tx_pub_->publish(out);
  }

  // MessageRx -> 业务话题
  void on_rx(const MessageRx & m)
  {
    auto it = rx_by_head_.find({m.head1, m.head2});
    if (it == rx_by_head_.end() || it->second == nullptr) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "收到未配置的帧 %02X %02X",
        m.head1, m.head2);
      return;
    }
    Bytes out;
    out.data = m.payload;
    it->second->pub->publish(out);
  }

  std::vector<TxPack> tx_packs_;
  std::vector<RxPack> rx_packs_;
  std::map<usart::Header, const RxPack *> rx_by_head_;
  rclcpp::Publisher<MessageTx>::SharedPtr tx_pub_;
  rclcpp::Subscription<MessageRx>::SharedPtr rx_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  rclcpp::spin(std::make_shared<PackNode>(options));
  rclcpp::shutdown();
  return 0;
}
