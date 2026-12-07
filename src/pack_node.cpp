// =============================================================================
// pack_node.cpp  ——  话题打包/解包节点
//
// 数据流：
//   业务话题 /cmd_a ──订阅──┐
//   业务话题 /cmd_b ──订阅──┤ 打包成 MessageTx ──> /message_Tx ──> serial_node
//                          │
//   /message_Rx ──订阅──> 按帧头匹配槽位 ──> 发布到 /state_a 等业务话题
//
// 业务话题统一用 std_msgs/UInt8MultiArray（原始字节），
// 这样不需要为每个业务定义消息类型；要换自定义消息，改 on_business_msg 即可。
// =============================================================================

#include "ros2_universal_serial/pack_node.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace ros2_universal_serial
{

using std::placeholders::_1;

PackNode::PackNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("pack_node", options)
{
  // 必须先创建 publisher，再按配置建订阅
  tx_pub_ = create_publisher<msg::MessageTx>("message_Tx", 100);
  rx_sub_ = create_subscription<msg::MessageRx>(
    "message_Rx", 100,
    [this](msg::MessageRx::SharedPtr msg) {on_serial_rx(*msg);});

  load_config();
}

// ---------------------------------------------------------------------------
// 配置解析
// ---------------------------------------------------------------------------
std::vector<std::string> PackNode::split_dot(const std::string & s)
{
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (c == '.') {
      out.push_back(cur);
      cur.clear();
    } else {
      cur.push_back(c);
    }
  }
  out.push_back(cur);
  return out;
}

bool PackNode::get_u8(
  const std::map<std::string, rclcpp::Parameter> & f,
  const std::string & key, uint8_t & out, const std::string & who)
{
  auto it = f.find(key);
  if (it == f.end()) {
    RCLCPP_ERROR(get_logger(), "%s 缺少字段 %s，已跳过该槽位", who.c_str(), key.c_str());
    return false;
  }
  if (it->second.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
    RCLCPP_ERROR(get_logger(), "%s.%s 必须是整数", who.c_str(), key.c_str());
    return false;
  }
  const int64_t v = it->second.as_int();
  if (v < 0 || v > 255) {
    RCLCPP_ERROR(
      get_logger(), "%s.%s = %ld 超出 0~255", who.c_str(), key.c_str(),
      static_cast<long>(v));
    return false;
  }
  out = static_cast<uint8_t>(v);
  return true;
}

bool PackNode::get_bool(
  const std::map<std::string, rclcpp::Parameter> & f,
  const std::string & key, bool & out, const std::string & who)
{
  auto it = f.find(key);
  if (it == f.end()) {
    RCLCPP_ERROR(get_logger(), "%s 缺少字段 %s，已跳过该槽位", who.c_str(), key.c_str());
    return false;
  }
  if (it->second.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
    RCLCPP_ERROR(get_logger(), "%s.%s 必须是 true/false", who.c_str(), key.c_str());
    return false;
  }
  out = it->second.as_bool();
  return true;
}

bool PackNode::get_str(
  const std::map<std::string, rclcpp::Parameter> & f,
  const std::string & key, std::string & out, const std::string & who)
{
  auto it = f.find(key);
  if (it == f.end()) {
    RCLCPP_ERROR(get_logger(), "%s 缺少字段 %s，已跳过该槽位", who.c_str(), key.c_str());
    return false;
  }
  if (it->second.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
    RCLCPP_ERROR(get_logger(), "%s.%s 必须是字符串", who.c_str(), key.c_str());
    return false;
  }
  out = it->second.as_string();
  if (out.empty()) {
    RCLCPP_WARN(get_logger(), "%s.topic 为空，已跳过该槽位", who.c_str());
    return false;
  }
  return true;
}

void PackNode::load_config()
{
  // list_parameters 会返回 "tx.cmd_a.head1" 这种完整名字
  const auto result = list_parameters({"tx", "rx"}, 10);

  std::map<std::string, std::map<std::string, rclcpp::Parameter>> tables;

  for (const auto & name : result.names) {
    auto parts = split_dot(name);
    if (parts.size() != 3) {
      RCLCPP_WARN(
        get_logger(), "忽略层级不对的参数 %s（应为 <tx|rx>.<槽位>.<字段>）",
        name.c_str());
      continue;
    }
    if (parts[0] != "tx" && parts[0] != "rx") {
      continue;
    }
    tables[parts[0] + "." + parts[1]][parts[2]] = get_parameter(name);
  }

  // ---------------- TX 槽位 ----------------
  for (auto & [full, fields] : tables) {
    auto parts = split_dot(full);
    if (parts[0] != "tx") {
      continue;
    }
    TxSlot s;
    s.name = parts[1];
    const std::string who = "tx." + s.name;

    if (!get_str(fields, "topic", s.topic, who)) {continue;}
    if (!get_u8(fields, "head1", s.head1, who)) {continue;}
    if (!get_u8(fields, "head2", s.head2, who)) {continue;}
    if (!get_u8(fields, "length", s.length, who)) {continue;}
    if (!get_bool(fields, "big_endian", s.big_endian, who)) {continue;}
    if (!get_u8(fields, "crc_type", s.crc_type, who)) {continue;}
    if (s.crc_type > 2) {
      RCLCPP_ERROR(
        get_logger(), "%s.crc_type = %u 只支持 0/1/2", who.c_str(), s.crc_type);
      continue;
    }

    // 检查话题名重复
    bool dup = false;
    for (const auto & other : tx_slots_) {
      if (other.topic == s.topic) {
        RCLCPP_ERROR(
          get_logger(), "%s 的话题 %s 与槽位 %s 重复，已跳过",
          who.c_str(), s.topic.c_str(), other.name.c_str());
        dup = true;
        break;
      }
    }
    if (dup) {continue;}

    const size_t idx = tx_slots_.size();
    s.sub = create_subscription<Bytes>(
      s.topic, 10,
      [this, idx](Bytes::SharedPtr msg) {on_business_msg(msg, idx);});

    tx_slots_.push_back(std::move(s));
  }

  // ---------------- RX 槽位 ----------------
  for (auto & [full, fields] : tables) {
    auto parts = split_dot(full);
    if (parts[0] != "rx") {
      continue;
    }
    RxSlot s;
    s.name = parts[1];
    const std::string who = "rx." + s.name;

    if (!get_str(fields, "topic", s.topic, who)) {continue;}
    if (!get_u8(fields, "head1", s.head1, who)) {continue;}
    if (!get_u8(fields, "head2", s.head2, who)) {continue;}
    if (!get_u8(fields, "length", s.length, who)) {continue;}

    s.pub = create_publisher<Bytes>(s.topic, 10);
    rx_slots_.push_back(std::move(s));
  }

  // ---------------- 汇总 ----------------
  if (tx_slots_.empty() && rx_slots_.empty()) {
    RCLCPP_ERROR(
      get_logger(),
      "没有解析到任何槽位。检查 params 文件里是否有 tx.<槽位>.* / rx.<槽位>.*");
    return;
  }

  RCLCPP_INFO(
    get_logger(), "pack_node 启动: TX %zu 个槽位, RX %zu 个槽位",
    tx_slots_.size(), rx_slots_.size());

  for (const auto & s : tx_slots_) {
    RCLCPP_INFO(
      get_logger(), "  TX %-10s %-16s 帧头=%02X %02X length=%u crc=%u %s",
      s.name.c_str(), s.topic.c_str(), s.head1, s.head2, s.length,
      s.crc_type, s.big_endian ? "大端" : "小端");
  }
  for (const auto & s : rx_slots_) {
    RCLCPP_INFO(
      get_logger(), "  RX %-10s %-16s 帧头=%02X %02X length=%u",
      s.name.c_str(), s.topic.c_str(), s.head1, s.head2, s.length);
  }
}

// ---------------------------------------------------------------------------
// TX：业务话题 -> MessageTx
// ---------------------------------------------------------------------------
void PackNode::on_business_msg(const Bytes::SharedPtr msg, size_t slot_index)
{
  if (slot_index >= tx_slots_.size()) {
    return;
  }
  const auto & s = tx_slots_[slot_index];

  if (msg->data.size() != s.length) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "槽位 %s 收到 %zu 字节，配置 length=%u",
      s.name.c_str(), msg->data.size(), s.length);
  }

  msg::MessageTx out;
  out.head1 = s.head1;
  out.head2 = s.head2;
  out.length = static_cast<uint8_t>(
    std::min<size_t>(msg->data.size(), 255));
  out.big_endian = s.big_endian;
  out.crc_type = s.crc_type;
  out.payload.assign(msg->data.begin(), msg->data.end());

  tx_pub_->publish(out);
}

// ---------------------------------------------------------------------------
// RX：MessageRx -> 业务话题
// ---------------------------------------------------------------------------
void PackNode::on_serial_rx(const msg::MessageRx & msg)
{
  for (const auto & s : rx_slots_) {
    if (s.head1 != msg.head1 || s.head2 != msg.head2) {
      continue;
    }
    if (s.length != 0 && msg.length != s.length) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "槽位 %s 期望 length=%u，实际 %u",
        s.name.c_str(), s.length, msg.length);
    }
    Bytes out;
    out.data = msg.payload;
    s.pub->publish(out);
    return;                       // 一帧只匹配一个槽位
  }

  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 2000,
    "收到未配置的帧: 帧头=%02X %02X length=%u",
    msg.head1, msg.head2, msg.length);
}

}  // namespace ros2_universal_serial

// -----------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // 关键：没有这个选项，YAML 里的嵌套参数不会自动声明，list_parameters 看不到
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<ros2_universal_serial::PackNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
