// =============================================================================
// pack_node.hpp  ——  话题打包/解包节点
//
// 职责：
//   TX：订阅若干业务话题（std_msgs/UInt8MultiArray），按配置打包成
//       MessageTx 发给 serial_node。
//   RX：订阅 MessageRx，按帧头匹配配置里的槽位，把 payload 发布到
//       对应的业务话题。
//
// 配置风格（嵌套 map，不用扁平数组）：
//   /pack_node:
//     ros__parameters:
//       tx:
//         cmd_a: {topic: /cmd_a, head1: 171, head2: 186, length: 4,
//                 big_endian: false, crc_type: 0}
//       rx:
//         state_a: {topic: /state_a, head1: 171, head2: 186, length: 4}
//
// 槽位名字随便起，代码按它们的实际数量遍历——不用留空槽。
// =============================================================================

#ifndef ROS2_UNIVERSAL_SERIAL__PACK_NODE_HPP_
#define ROS2_UNIVERSAL_SERIAL__PACK_NODE_HPP_

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "ros2_universal_serial/msg/message_rx.hpp"
#include "ros2_universal_serial/msg/message_tx.hpp"

namespace ros2_universal_serial
{

class PackNode : public rclcpp::Node
{
public:
  explicit PackNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PackNode() override = default;

private:
  using Bytes = std_msgs::msg::UInt8MultiArray;

  // 一个 TX 槽位：业务话题 -> 串口帧
  struct TxSlot
  {
    std::string name;          // 槽位名（配置文件里的 key）
    std::string topic;         // 业务话题
    uint8_t head1{0xAB};
    uint8_t head2{0xBA};
    uint8_t length{0};
    bool big_endian{false};
    uint8_t crc_type{0};
    rclcpp::Subscription<Bytes>::SharedPtr sub;
  };

  // 一个 RX 槽位：串口帧 -> 业务话题
  struct RxSlot
  {
    std::string name;
    std::string topic;
    uint8_t head1{0xAB};
    uint8_t head2{0xBA};
    uint8_t length{0};
    rclcpp::Publisher<Bytes>::SharedPtr pub;
  };

  void load_config();

  // 从 "tx.cmd_a.head1" 这种参数名里提取槽位
  static std::vector<std::string> split_dot(const std::string & s);

  // 取一个必填字段，缺失或类型不对返回 false
  bool get_u8(const std::map<std::string, rclcpp::Parameter> & f,
              const std::string & key, uint8_t & out, const std::string & who);
  bool get_bool(const std::map<std::string, rclcpp::Parameter> & f,
                const std::string & key, bool & out, const std::string & who);
  bool get_str(const std::map<std::string, rclcpp::Parameter> & f,
               const std::string & key, std::string & out, const std::string & who);

  void on_business_msg(const Bytes::SharedPtr msg, size_t slot_index);
  void on_serial_rx(const msg::MessageRx & msg);

  std::vector<TxSlot> tx_slots_;
  std::vector<RxSlot> rx_slots_;

  rclcpp::Publisher<msg::MessageTx>::SharedPtr tx_pub_;
  rclcpp::Subscription<msg::MessageRx>::SharedPtr rx_sub_;
};

}  // namespace ros2_universal_serial

#endif  // ROS2_UNIVERSAL_SERIAL__PACK_NODE_HPP_
