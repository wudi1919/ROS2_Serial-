# ros2_universal_serial

配置驱动的 ROS 2 通用串口框架。两个节点，各管一件事：

```
业务话题 ──[codec_node]──> /packet_tx ──[uart_node]──> 串口
业务话题 <─[codec_node]── /packet_rx <─[uart_node]──< 串口
```

| 节点 | 文件 | 只做 | 不懂 |
|---|---|---|---|
| **`uart_node`** | `src/uart_node.cpp` | `id+payload` ↔ 帧 ↔ 串口 | 话题、消息类型、Codec |
| **`codec_node`** | `src/codec_node.cpp` | 业务话题 ↔ payload 字节 | 串口、帧头、CRC |

两个都是单文件实现，源码量 1200 行，配置两份。

## 帧结构

```
SOF | VERSION | ID | SEQ | LEN | PAYLOAD | CRC
 1B     1B      1B    1B    1B    LEN B    0/1/2B
```

| 字段 | 说明 |
|---|---|
| SOF | 帧起始，默认 `0xAA` |
| VERSION | 协议版本，默认 `0x01` |
| ID | 包类型，每包唯一 |
| SEQ | 序列号，每 ID 独立自增，用于检测丢包 |
| LEN | payload 字节数（0~250），接收端靠它切帧 |
| CRC | 覆盖范围可配：整帧 / 仅 payload |

**CRC 算法**：`none` / `crc8_atm`(0x07) / `crc16_modbus`(0xA001) / `crc8_dallas`(0x31 反射 0x8C)

## 文件结构

```
ros2_universal_serial/
├── src/
│   ├── uart_node.cpp     串口层（帧/CRC/队列/线程）
│   └── codec_node.cpp    业务层（话题/Codec 注册表）
├── msg/
│   ├── PacketTx.msg      id + payload
│   └── PacketRx.msg      id + seq + payload
├── config/
│   ├── uart.yaml         串口层配置
│   └── codec.yaml        业务层配置
├── launch/universal_serial.launch.py
├── tools/test_uart.sh    一键自测
├── package.xml
└── CMakeLists.txt
```

## 快速开始

```bash
cd ~/Desktop/ROS2_Code/ros2_universal_serial
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

ros2 launch ros2_universal_serial universal_serial.launch.py
```

或者分开起：

```bash
ros2 run ros2_universal_serial uart_node --ros-args \
  -p config_file:=$(ros2 pkg prefix ros2_universal_serial)/share/ros2_universal_serial/config/uart.yaml

ros2 run ros2_universal_serial codec_node --ros-args \
  -p config_file:=$(ros2 pkg prefix ros2_universal_serial)/share/ros2_universal_serial/config/codec.yaml
```

启动日志：

```
uart_node 启动（只做串口）| SOF=0xAA VER=0x01 CRC=2 range=all
串口已打开: /dev/ttyUSB0 @ 115200

codec_node 启动: 2 个包
  TX ID=0x41 cmd_vel    CmdVelCodec   -> /cmd_vel
  RX ID=0x42 telemetry  BytesCodec    -> /telemetry
```

试一下：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 1.2}}"
# 串口写出: AA 01 41 00 0C 00 00 00 3F 00 00 00 00 9A 99 99 3F F1
#              ↑  ↑  ↑  ↑  ↑
#            SOF VER ID SEQ LEN
```

## 配置怎么用

### 1. 两份配置，各管一件事

| 文件 | 给谁 | 管什么 |
|---|---|---|
| `config/uart.yaml` | `uart_node` | 串口参数、帧格式、队列、发送策略 |
| `config/codec.yaml` | `codec_node` | 包表：ID / 方向 / 话题 / Codec |

启动时用参数 `config_file` 指定（必须）：

```bash
ros2 run ros2_universal_serial uart_node --ros-args -p config_file:=/绝对路径/uart.yaml
```

### 2. `uart.yaml`

```yaml
uart:
  serial:
    device: /dev/ttyUSB0
    baudrate: 115200
    parity: none              # none / odd / even
    stop_bits: 1              # 1 / 2
    reconnect_interval: 2.0

  protocol:
    sof: 0xAA                 # 帧起始
    version: 0x01             # 协议版本
    max_payload: 250
    crc:
      type: crc8_atm          # none / crc8_atm / crc16_modbus / crc8_dallas
      range: all              # all = SOF..PAYLOAD / payload = 只算 payload

  queues:
    tx_capacity: 200
    rx_capacity: 200
  threads:
    executor: 3

  tx_policies:                # 每个 ID 的发送策略，默认 fifo
    - {id: 0x41, policy: latest}
```

| 字段 | 默认 | 说明 |
|---|---|---|
| `serial.device` | `/dev/ttyUSB0` | 设备路径 |
| `serial.baudrate` | `115200` | 9600 ~ 921600 |
| `serial.parity` | `none` | 校验位 |
| `serial.stop_bits` | `1` | 停止位 |
| `protocol.sof` | `0xAA` | 帧起始字节 |
| `protocol.version` | `0x01` | 版本，收端不符会拒帧 |
| `protocol.crc.type` | `crc8_atm` | 校验算法 |
| `protocol.crc.range` | `all` | 校验范围 |
| `queues.tx_capacity` | `200` | 发送队列上限 |
| `queues.rx_capacity` | `200` | 接收队列上限 |
| `threads.executor` | `3` | ROS 执行器线程数 |
| `tx_policies[].policy` | `fifo` | `fifo` / `latest` |

### 3. `codec.yaml`

```yaml
uart:
  packets:
    - name: cmd_vel
      id: 0x41
      direction: tx           # tx = 话题->串口 / rx = 串口->话题
      topic: /cmd_vel
      codec: CmdVelCodec      # 必须是已注册的 Codec
      qos_depth: 10

    - name: telemetry
      id: 0x42
      direction: rx
      topic: /telemetry
      codec: BytesCodec
```

| 字段 | 必填 | 说明 |
|---|---|---|
| `name` | ✅ | 仅用于日志 |
| `id` | ✅ | 包 ID，**全局唯一**，重复启动报错 |
| `direction` | ✅ | `tx` / `rx` |
| `topic` | ✅ | 业务话题 |
| `codec` | ✅ | 已注册的 Codec 名，写错启动报错并列出可用项 |
| `qos_depth` | ❌ | 默认 10 |

### 4. 覆盖串口参数

不用改 YAML，命令行直接给：

```bash
ros2 run ros2_universal_serial uart_node --ros-args \
  -p config_file:=/path/uart.yaml \
  -p device:=/dev/ttyACM0 \
  -p baudrate:=921600
```

或 launch：

```bash
ros2 launch ros2_universal_serial universal_serial.launch.py device:=/dev/ttyACM0
```

### 5. 配置错了会怎样

启动即报错退出：

```
[FATAL] 配置加载失败: packet id 65 重复：cmd_vel 与 cmd_vel2
[FATAL] 配置加载失败: codec "TwistCodec" 未注册，已注册：BytesCodec CmdVelCodec
[FATAL] 配置加载失败: packet cmd_vel.direction=tx2 只支持 tx/rx
[FATAL] 配置加载失败: crc.type=crc32 只支持 none/crc8_atm/crc16_modbus/crc8_dallas
```

## 内置 Codec

| 名字 | 消息类型 | 布局（小端） | 长度 |
|---|---|---|---|
| `CmdVelCodec` | `geometry_msgs/Twist` | linear.x, linear.y, angular.z | 12 |
| `BytesCodec` | `std_msgs/UInt8MultiArray` | 字节透传 | 任意 |

显式逐字段编码，**不依赖 struct 内存布局**。

## 新增数据

### 情况 A：已有 Codec

`codec.yaml` 加一条，**不用重新编译**：

```yaml
    - name: cmd_vel2
      id: 0x43
      direction: tx
      topic: /cmd_vel2
      codec: CmdVelCodec
```

### 情况 B：新数据类型

在 `src/codec_node.cpp` 里加一个类 + 一行注册，两处：

```cpp
// ① 类（放在 BytesCodec 后面）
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

// ② 注册（和现有两行放一起）
[[maybe_unused]] static const bool g_reg_xxx =
  (CodecRegistry::instance().add("XxxCodec", [] {return std::make_shared<XxxCodec>();}), true);
```

重新编译即可。

## 队列与线程

| 线程 | 数量 | 职责 |
|---|---|---|
| ROS Executor | `threads.executor`（默认 3） | 订阅回调、定时器 |
| TX 线程 | 1 | 唯一写串口者，从队列取帧组帧发送 |
| RX 线程 | 1 | 读串口、拆帧、塞接收队列（**不发 ROS 消息**） |

- RX 队列由 ROS 定时器（1ms）排空并发布
- `fifo`：保序，队列满丢新帧
- `latest`：同 ID 只留最新一条，适合 `/cmd_vel`
- 关闭顺序：置停止位 → 唤醒队列 → 关串口（打断 poll）→ join 线程

实测退出耗时 **0.12 秒**。

## 运行状态

每秒一行日志：

```
TX 100 帧 (丢 0 替换 12 写错 0 队列 0) | RX 98 帧 (CRC错 0 长度错 0 重同步 0 队列丢 0)
```

| 项 | 含义 |
|---|---|
| 丢 | 队列满丢弃数 |
| 替换 | `latest` 策略下被覆盖的帧数 |
| 写错 | 串口写失败次数 |
| 重同步 | 找帧头滑过的字节数 |

## 测试

```bash
bash tools/test_uart.sh
```

用 socat 虚拟串口，自测覆盖：

| 项目 | 结果 |
|---|---|
| `/cmd_vel` → 帧 | 结构 + CRC 正确 |
| 帧 → `/telemetry` | 3 字节、2 字节都对 |
| 坏 CRC | 丢弃 |

手工验证更多场景（多种 CRC、变长、多包并发）可改 `config/*.yaml` 后重跑。

## 已知限制

- **数据位固定 8**
- **单帧 payload ≤ 250 字节**
- **无 ACK / 重传**，丢帧只能统计
- **不支持 YAML 热更新**，改完重启
- 未在真硬件验证（全部虚拟串口）

## License

Apache-2.0
