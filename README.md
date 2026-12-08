# usart_framework

配置驱动的 ROS 2 通用串口框架，**按职责拆成 6 个独立包**，每个包只做一件事。
非 ROS 的层（CRC / 帧 / 串口）可以脱离 ROS 单独复用。

```
业务话题 ──[codec_node]──> /packet_tx ──[uart_node]──> 串口
业务话题 <─[codec_node]── /packet_rx <─[uart_node]──< 串口
```

## 包划分

| 包 | 职责 | 依赖 | 是否依赖 ROS |
|---|---|---|---|
| **`usart_crc`** | CRC 算法（ATM / MODBUS / Dallas） | — | ❌ |
| **`usart_protocol`** | 帧结构、组帧、拆帧、重同步 | usart_crc | ❌ |
| **`usart_transport`** | 串口打开 / 读写 / 关闭（termios） | — | ❌ |
| **`usart_interfaces`** | `PacketTx` / `PacketRx` 消息 | — | ✅ |
| **`usart_codec`** | 消息 ↔ payload 编解码 + 注册表 | rclcpp, geometry_msgs, std_msgs | ✅ |
| **`usart_driver`** | 两/三个节点（串口层、业务层、可选速度保护）、配置、launch | 上面全部 | ✅ |

依赖方向是单向的：

```
usart_crc ← usart_protocol ← usart_driver → usart_transport
                                 ↓
                            usart_codec → usart_interfaces
```

## 帧结构

```
SOF | VERSION | ID | SEQ | LEN | PAYLOAD | CRC
 1B     1B      1B    1B    1B    LEN B    0/1/2B
```

| 字段 | 说明 |
|---|---|
| SOF | 帧起始，默认 `0xAA` |
| VERSION | 协议版本，默认 `0x01`，收端不符拒帧 |
| ID | 包类型，每包唯一 |
| SEQ | 序列号，每 ID 独立自增 |
| LEN | payload 字节数（0~250），接收端靠它切帧 |
| CRC | 覆盖范围可配：整帧 / 仅 payload |

**CRC 算法**：`none` / `crc8_atm`(0x07) / `crc16_modbus`(0xA001) / `crc8_dallas`(0x31 反射 0x8C)

## 目录结构

```
usart_framework/
├── usart_crc/src/crc.cpp
│   └── include/usart_crc/crc.hpp
├── usart_protocol/src/protocol_manager.cpp
│   └── include/usart_protocol/{frame.hpp, protocol_manager.hpp}
├── usart_transport/src/serial_port.cpp
│   └── include/usart_transport/serial_port.hpp
├── usart_interfaces/msg/{PacketTx,PacketRx}.msg
├── usart_codec/src/builtin_codecs.cpp
│   └── include/usart_codec/{codec_base,codec_registry,builtin_codecs}.hpp
└── usart_driver/
    ├── src/{uart_node,codec_node}.cpp
    ├── config/{uart,codec}.yaml
    ├── launch/universal_serial.launch.py
    └── tools/test_uart.sh
```

根目录就是 colcon workspace。

## 快速开始

```bash
cd ~/Desktop/ROS2_Code/ros2_universal_serial
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

ros2 launch usart_driver universal_serial.launch.py device:=/dev/ttyACM0
```

或者分开起：

```bash
ros2 run usart_driver uart_node --ros-args \
  -p config_file:=<install>/usart_driver/share/usart_driver/config/uart.yaml

ros2 run usart_driver codec_node --ros-args \
  -p config_file:=<install>/usart_driver/share/usart_driver/config/codec.yaml
```

启动日志：

```
uart_node 启动（只做串口）| SOF=0xAA VER=0x01 CRC=crc8_atm range=all
串口已打开: /dev/ttyUSB0 @ 115200
codec_node 启动: 1 TX 包, 1 RX 包
  TX ID=0x41 cmd_vel    TwistCodec   -> /cmd_vel
  RX ID=0x42 telemetry  BytesCodec   -> /telemetry
```

试一下：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 1.2}}"
# 串口: AA 01 41 00 0C 00 00 00 3F 00 00 00 00 9A 99 99 3F F1
```

## 配置

两份配置，各管一件事：

### `usart_driver/config/uart.yaml`（串口层）

```yaml
uart:
  serial:
    device: /dev/ttyUSB0
    baudrate: 115200
    parity: none              # none / odd / even
    stop_bits: 1              # 1 / 2
    reconnect_interval: 2.0

  protocol:
    sof: 0xAA
    version: 0x01
    max_payload: 250
    crc:
      type: crc8_atm          # none / crc8_atm / crc16_modbus / crc8_dallas
      range: all              # all / payload

  queues:
    tx_capacity: 200
    rx_capacity: 200

  threads:
    executor: 3

  tx_policies:                # 每 ID 的发送策略，默认 fifo
    - {id: 0x41, policy: latest}
```

### `usart_driver/config/codec.yaml`（业务层）

```yaml
uart:
  packets:
    - name: cmd_vel
      id: 0x41
      direction: tx           # tx = 话题->串口 / rx = 串口->话题
      topic: /cmd_vel
      codec: TwistCodec
      qos_depth: 10

    - name: telemetry
      id: 0x42
      direction: rx
      topic: /telemetry
      codec: BytesCodec
```

### 运行参数

| 参数 | 说明 |
|---|---|
| `config_file` | YAML 路径（**必须**） |
| `device` | 覆盖 YAML 里的串口设备（可选） |
| `baudrate` | 覆盖 YAML 里的波特率（可选） |

```bash
ros2 run usart_driver uart_node --ros-args \
  -p config_file:=/path/uart.yaml -p device:=/dev/ttyACM0 -p baudrate:=921600
```

### 配置错误

启动即报错退出：

```
[FATAL] 配置加载失败: codec "TwistCodec" 未注册，已注册：BytesCodec TwistCodec
[FATAL] 配置加载失败: packet id 65 重复：cmd_vel 与 cmd_vel2
[FATAL] 配置加载失败: crc.type=crc32 只支持 none/crc8_atm/crc16_modbus/crc8_dallas
[FATAL] 配置加载失败: serial.baudrate=12345 不支持，可选：9600/19200/.../921600
[FATAL] 配置加载失败: protocol.max_payload=300 超出范围 [1, 250]
[FATAL] 配置加载失败: threads.executor=0 超出范围 [1, 8]
[FATAL] 配置加载失败: packet a.topic="cmd_vel" 必须是以 / 开头的绝对话题名
[FATAL] 配置加载失败: packet a.qos_depth=0 超出范围 [1, 1000]
```

校验项：波特率白名单、停止位 1/2、校验位 none/odd/even、`reconnect_interval` 有限数、
`max_payload` 1~250、队列容量 1~100000、执行器 1~8、`qos_depth` 1~1000、话题必须绝对路径。

## 内置 Codec

| 名字 | 消息类型 | 布局（小端） | 长度 |
|---|---|---|---|
| `TwistCodec` | `geometry_msgs/Twist` | linear.x, linear.y, angular.z | 12 |
| `BytesCodec` | `std_msgs/UInt8MultiArray` | 字节透传 | 任意 |

显式逐字段编码，不依赖 struct 内存布局。

### 新增一个 Codec

**① 写类**（`usart_codec/include/usart_codec/builtin_codecs.hpp`）

```cpp
class XxxCodec : public TypedCodec<my_msgs::msg::Xxx>
{
public:
  const char * name() const override {return "XxxCodec";}
protected:
  std::vector<uint8_t> pack(const my_msgs::msg::Xxx & m) override {
    std::vector<uint8_t> out;
    put_f32_le(out, m.a);
    put_f32_le(out, m.b);
    return out;
  }
  bool unpack(const std::vector<uint8_t> & p, my_msgs::msg::Xxx & m) override {
    if (p.size() != 8) {return false;}
    m.a = get_f32_le(p, 0);
    m.b = get_f32_le(p, 4);
    return true;
  }
};
```

**② 实现 + 注册**（`usart_codec/src/builtin_codecs.cpp` 末尾）

```cpp
const bool g_reg_xxx =
  (CodecRegistry::instance().add("XxxCodec", [] {return std::make_shared<XxxCodec>();}), true);
```

**③ 在 `ensure_builtin_registered()` 里引用一下**（防止静态库丢弃）

```cpp
void ensure_builtin_registered()
{
  (void)g_reg_twist;
  (void)g_reg_bytes;
  (void)g_reg_xxx;        // ← 新增
}
```

然后 YAML 里写 `codec: XxxCodec`。

## 在别的 ROS 2 工程里复用

| 你想要 | 依赖 |
|---|---|
| 只要 CRC | `usart_crc` |
| CRC + 帧解析 | `usart_crc` + `usart_protocol` |
| 还要串口 | `+ usart_transport` |
| 还要节点 | `+ usart_codec` + `usart_interfaces` + `usart_driver` |

前三个包完全不含 ROS 头文件，可以塞进任何 C++17 工程。

## 队列与线程

| 线程 | 数量 | 职责 |
|---|---|---|
| ROS Executor | `threads.executor`（默认 3） | 订阅回调、定时器 |
| TX 线程 | 1 | 唯一写串口者，从队列取帧组帧发送 |
| RX 线程 | 1 | 读串口、拆帧、塞接收队列（不发 ROS 消息） |

- RX 队列由 ROS 定时器（1ms）排空并发布
- `fifo`：保序；`latest`：同 ID 只留最新
- 关闭顺序：置停止位 → 唤醒队列 → 关串口 → join 线程

实测退出耗时 **0.12 秒**。

## 单元测试

纯字节级测试，不依赖 ROS / 串口 / 硬件：

```bash
colcon test --packages-select usart_crc usart_protocol usart_codec
colcon test-result --verbose
# Summary: 29 tests, 0 errors, 0 failures
```

| 包 | 用例 | 覆盖 |
|---|---|---|
| `usart_crc` | 8 | 三种算法与独立参照实现对比、空输入、长度表、字符串映射 |
| `usart_protocol` | 12 | 往返、粘包、半包、逐字节、垃圾前置重同步、CRC 错恢复、版本不符、超长 LEN、四种 CRC、payload-only 范围、空 payload、reset |
| `usart_codec` | 6 | Twist 字节布局（偏移+字节序）、往返、长度错误拒绝、BytesCodec、注册表 |

> 测试用**独立实现**算 CRC 做参照，不是拿库的结果验证自己。

## 安全保护（可选）

机器人场景建议开启 `cmd_vel_guard`：

```
/cmd_vel (Twist) ──限幅/超时零速──> /cmd_vel_safe ──> codec_node ──> 串口
```

```bash
ros2 launch usart_driver universal_serial.launch.py safety:=true
```

同时把 `codec.yaml` 里 cmd_vel 的 topic 改成 `/cmd_vel_safe`。

| 保护 | 参数 | 默认 |
|---|---|---|
| 速度限幅 | `max_linear_x` / `max_linear_y` / `max_angular_z` | 1.0 / 1.0 / 3.0 |
| 超时零速 | `cmd_timeout` | 0.5 s（0=关闭） |
| 零速心跳 | `zero_resend_period` | 0.5 s |

实测：

```
下发 vx=5.0 vy=-7.0 wz=9.0  ->  (1.0, -1.0, 3.0)     限幅 PASS
下发 vx=0.5                 ->  (0.5, 0.0, 0.0)      透传 PASS
静默 1.5 秒                  ->  收到 3 个零速帧       超时 PASS
```

## 测试

```bash
bash usart_driver/tools/test_uart.sh
```

| 项目 | 结果 |
|---|---|
| `/cmd_vel` → 帧 | 结构 + CRC 正确 |
| 帧 → `/telemetry` | 长度随帧变化 |
| 坏 CRC | 丢弃 |

## 已知限制

- 数据位固定 8
- 单帧 payload ≤ 250 字节
- 无 ACK / 重传
- 不支持 YAML 热更新
- 未在真硬件验证

## License

Apache-2.0
