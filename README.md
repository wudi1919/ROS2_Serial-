# ros2_universal_serial

一个**配置驱动**的 ROS 2 串口通讯框架。所有数据类型共用同一套帧结构，每种数据只差一个帧头——**加一个通讯包只需要改 YAML，不用改代码**。

```
业务话题 ──pack──> [head][len?][seq?][payload][crc][end?] ──> 串口
业务话题 <─unpack─ [head][len?][seq?][payload][crc][end?] <── 串口
```

帧里放什么、什么顺序、校验用什么，全在 YAML 里配。

## 特性

| 能力 | 说明 |
|---|---|
| **配置驱动** | 增删改一个通讯包 = 改 `config/usart_packets.yaml` 一个条目 |
| **每包独立帧头** | 帧头即包类型标识，不同设备/指令可共存于一条链路 |
| **帧信封可配** | `len` / `seq` 开关与顺序、可选帧尾，能逐字节复现别的协议 |
| **四种校验可选** | `0` 无 / `1` CRC8-ATM / `2` CRC16-MODBUS / `3` CRC8-Dallas，每包独立 |
| **校验范围可选** | `crc_range: all` 整帧 / `payload` 只算 payload |
| **序列号** | 每包独立递增，接收端统计丢帧 |
| **大小端可配** | `big_endian` + `field_width`，节点自动分块翻转 |
| **线程数可配** | `threads.executor` / `threads.io` / `threads.tx`，12~16 线程按需 |
| **背压策略** | `drop_oldest` 保实时 / `block` 不丢帧 / `error` 暴露问题 |
| **运行监控** | `/serial_status` 每秒发布收发频率、丢包率、CRC 错误率 |
| **断线自愈** | 打不开自动重试；写入 EAGAIN 退让重试不断链 |
| **可干净退出** | 析构停线程、关串口，Ctrl+C 不卡死 |

## 帧格式

帧信封可配置（`frame` 段），默认是「2 字节头 + seq + payload + crc」：

```
┌───────┬───────┬─────────┬───────────────┬──────────┬────────┐
│ head1 │ head2 │ [len]   │    payload    │   crc    │ [end]  │
│  1B   │  1B   │ [seq]   │   length 字节  │ 0/1/2 B  │ [1B]   │
└───────┴───────┴─────────┴───────────────┴──────────┴────────┘
```

| 配置 | 含义 |
|---|---|
| `frame.seq` | 帧里是否带序列号（默认 `true`） |
| `frame.len` | 帧里是否带长度字节（默认 `false`） |
| `frame.order` | 两者都开时谁在前：`seq_len`（默认）/ `len_seq` |
| `frame.tx_end` / `frame.rx_end` | 帧尾字节。`0` = 不加；非 `0` = 发送时追加、接收时必须匹配，否则丢帧 |

三种典型信封（实测）：

| 配置 | 帧（payload = `11 22`） |
|---|---|
| `seq: true, len: false` | `A0 B0 00 11 22 15` |
| `seq: true, len: true, order: seq_len` | `A0 B0 00 02 11 22 EB` |
| `seq: true, len: true, order: len_seq, tx_end: 253` | `FC 41 02 00 11 22 9B FD` |

| crc_type | 算法 | 参数 | CRC 字节数 |
|---|---|---|---|
| 0 | 不校验 | — | 0 |
| 1 | **CRC-8/ATM** | 多项式 `0x07`，初值 `0x00`，不反转 | 1 |
| 2 | **CRC-16/MODBUS** | 多项式 `0xA001`（反射），初值 `0xFFFF`，低字节在前 | 2 |
| 3 | **CRC-8/Dallas-Maxim** | 多项式 `0x31`（反射形式 `0x8C`），初值 `0x00` | 1 |

**覆盖范围**由每包的 `crc_range` 决定：

| crc_range | 覆盖 |
|---|---|
| `all`（默认） | `head + seq + len + payload` 整帧 |
| `payload` | 只覆盖 payload |

四种都已实测（同一 payload 的 CRC 字节各不相同）：

```
crc_type=0  无校验              C0 50 00 11 22 33 44
crc_type=1  CRC8/ATM            C0 50 00 11 22 33 44 DE
crc_type=2  CRC16/MODBUS        C0 50 00 11 22 33 44 66 A9
crc_type=3  CRC8/Dallas-Maxim   C0 50 00 11 22 33 44 4D
```

> 帧里**默认不带长度字节**，收发双方靠「帧头 → length」的配置映射定帧；
> 需要带长度字节时把 `frame.len` 设为 `true`。改长度必须两端同步改。

## 目录结构

```
ros2_universal_serial/
├── include/ros2_universal_serial/
│   └── usart.hpp              # 帧编解码 + 拆帧器 + POD<->字节（不依赖 ROS）
├── src/
│   └── usart_node.cpp         # 串口通讯节点
├── msg/
│   └── SerialStatus.msg       # 运行状态消息
├── config/
│   ├── usart_packets.yaml     # 包表 + 串口参数（主要改这个）
│   └── ros_bridge_compat.yaml # 兼容 408lib/ROS_Bridge 的协议配置
├── launch/
│   └── universal_serial.launch.py
├── examples/
│   └── twist_adapter/         # 接入 408lib/ROS_Bridge 的适配节点示例
├── tools/
│   └── test_serial.sh         # 免硬件自测（socat 虚拟串口）
├── package.xml
└── CMakeLists.txt
```

## 快速开始

```bash
cd ~/Desktop/ROS2_Code/ros2_universal_serial
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

```bash
# 真实串口
ros2 run ros2_universal_serial usart_node --ros-args \
  --params-file install/ros2_universal_serial/share/ros2_universal_serial/config/usart_packets.yaml

# 或者用 launch（带串口覆盖）
ros2 launch ros2_universal_serial universal_serial.launch.py port:=/dev/ttyUSB0
```

启动日志会打印解析出的全部包：

```
usart_node 启动: 1 个 TX 包, 1 个 RX 包
  TX AB BA len=4   crc=2 小端 demo_cmd   -> /demo_cmd
  RX C0 D0 len=4   crc=2 小端 demo_state -> /demo_state
串口已打开: /dev/ttyUSB0 @ 115200
```

发送一帧：

```bash
ros2 topic pub -r 10 /demo_cmd std_msgs/msg/UInt8MultiArray "{data: [1,2,3,4]}"
# 串口写出: AB BA 00 01 02 03 04 xx xx
```

接收：

```bash
ros2 topic echo /demo_state
```

## 配置

配置文件只有一个：`config/usart_packets.yaml`（安装后在 `share/ros2_universal_serial/config/`）。

### 完整示例（可直接复制改名用）

```yaml
/usart_node:
  ros__parameters:
    # ---------------- 串口 ----------------
    port: /dev/ttyUSB0
    baudrate: 115200
    parity: none              # none / odd / even
    stop_bits: 1              # 1 / 15(=1.5) / 2
    flow_control: none        # none / hardware / software
    reconnect_interval: 2.0   # 打不开时重试间隔（秒）

    # ---------------- 帧信封 ----------------
    # 决定帧长什么样：[head1][head2][len?][seq?][payload][crc][end?]
    frame:
      seq: true               # 帧里带不带序列号
      len: false              # 帧里带不带长度字节
      order: seq_len          # 两者都开时谁在前：seq_len | len_seq
      tx_end: 0               # 发送帧尾，0=不加；非0=CRC 后追加该字节
      rx_end: 0               # 接收帧尾，0=不要求；非0=必须以该字节结尾

    # ---------------- 线程 ----------------
    threads:
      executor: 3             # ROS 执行器线程数（1=单线程，接近传统节点）
      io: 2                   # 串口异步 IO 线程数
      tx: true                # true=独立 TX 线程+队列；false=回调内直接写

    # ---------------- 发送队列 ----------------
    tx_queue_size: 200        # 队列深度
    tx_qos_depth: 100         # 订阅 QoS 深度
    drop_policy: drop_oldest  # drop_oldest / block / error

    # ---------------- 包表 ----------------
    packets:
      tx:                     # ROS 话题 -> 串口
        demo_cmd:
          head1: 171          # 0xAB
          head2: 186          # 0xBA
          length: 4           # payload 字节数
          crc_type: 2         # 0 无 / 1 CRC8-ATM / 2 CRC16-MODBUS / 3 CRC8-Dallas
          crc_range: all      # all = 整帧 / payload = 只算 payload
          big_endian: false   # true 时按 field_width 分块翻转
          topic: /demo_cmd

      rx:                     # 串口 -> ROS 话题
        demo_state:
          head1: 192          # 0xC0
          head2: 208          # 0xD0
          length: 4
          crc_type: 2
          crc_range: all
          big_endian: false
          topic: /demo_state
```

### 参数表

| 参数 | 默认 | 说明 |
|---|---|---|
| `port` | `/dev/ttyUSB0` | 设备路径 |
| `baudrate` | `115200` | 波特率 |
| `parity` | `none` | `none` / `odd` / `even` |
| `stop_bits` | `1` | `1` / `15`(=1.5) / `2` |
| `flow_control` | `none` | `none` / `hardware` / `software` |
| `reconnect_interval` | `2.0` | 打不开时重试间隔（秒） |
| `frame.seq` | `true` | 帧里带不带序列号 |
| `frame.len` | `false` | 帧里带不带长度字节（**不是** payload 长度，payload 长度看包的 `length`） |
| `frame.order` | `seq_len` | `seq_len` / `len_seq` |
| `frame.tx_end` | `0` | 发送帧尾字节，`0` = 不加 |
| `frame.rx_end` | `0` | 接收帧尾字节，`0` = 不要求 |
| `threads.executor` | `3` | ROS 执行器线程数；`1` 时行为接近传统节点 |
| `threads.io` | `2` | 串口异步 IO 线程数 |
| `threads.tx` | `true` | `true`=独立 TX 线程+队列；`false`=回调内直接写 |
| `tx_queue_size` | `200` | 发送队列深度 |
| `tx_qos_depth` | `100` | 订阅 QoS 深度 |
| `drop_policy` | `drop_oldest` | `drop_oldest` / `block` / `error` |

> 数据位固定 **8 位**（`serial_driver` 不支持配置数据位）。

### 包表字段

| 字段 | 必填 | 说明 |
|---|---|---|
| `head1` / `head2` | ✅ | 帧头，**全局唯一**，重复会报错并跳过该包 |
| `length` | ✅ | payload 字节数（0~250），收发两端必须一致 |
| `crc_type` | ✅ | `0` 无 / `1` CRC8-ATM / `2` CRC16-MODBUS / `3` CRC8-Dallas |
| `crc_range` | ❌ | `all`（默认，覆盖 head..payload）/ `payload`（只算 payload） |
| `topic` | ✅ | 业务话题名 |
| `big_endian` | ❌ | `true` 时节点按 `field_width` 分块翻转字节序 |
| `field_width` | `big_endian: true` 时必填 | 每个字段的字节数，必须整除 `length` |

### 四个易错点

1. **十六进制写十进制**：`head1: 171  # 0xAB`。ROS 2 的 YAML 解析器不保证支持 `0xAB`。
2. **`length` ≠ `frame.len`**：前者是 payload 有多少字节；后者是"帧里要不要放一个长度字节"。
3. **帧头全局唯一**：`tx` 和 `rx` 加起来不能重复，否则启动时报错并跳过该包。
4. **`crc_range` 默认是 `all`**：如果对端只算 payload，必须显式写 `crc_range: payload`，否则 CRC 对不上。

## 兼容其它协议（示例：408lib/ROS_Bridge）

调整 `frame` 与包字段，可以逐字节复现别的协议。例如 `FC 41 <len> <seq> <payload> <crc8(payload)> FD`：

```yaml
/usart_node:
  ros__parameters:
    port: /dev/ttyUSB0
    baudrate: 115200
    frame:
      seq: true
      len: true
      order: len_seq        # 他们 len 在前
      tx_end: 253           # 0xFD
      rx_end: 237           # 0xED
    packets:
      tx:
        velocity:
          head1: 252        # 0xFC
          head2: 65         # 0x41
          length: 12        # 3 × float32
          crc_type: 3       # Dallas/Maxim
          crc_range: payload # 只算 payload
          topic: /cmd_vel_bytes
```

实测（vx=0.5, vy=0, wz=1.2）：

```
我们生成: FC 41 0C 00 00 00 00 3F 00 00 00 00 9A 99 99 3F 0F FD
他们期望: FC 41 0C 00 00 00 00 3F 00 00 00 00 9A 99 99 3F 0F FD
结果: 完全一致
```

### 完整替换示例

`examples/twist_adapter/` 里有一个可直接用的适配节点，把 `/cmd_vel`（Twist）
转成字节、把字节转回 `TaskStatus`，并带限幅和超时零速保护。

用法见 [examples/twist_adapter/README.md](examples/twist_adapter/README.md)。

实测（用对方仓库的 `pty_sim.py` 当 STM32 模拟器）：

```
Twist vx=+0.50 wz=+1.20  ->  模拟器收到 CMD vx=+0.500 wz=+1.200
Twist vx=+5.00 wz=+9.00  ->  限幅为 vx=+1.000 wz=+3.000
停发 cmd_vel 0.5s 后      ->  自动连续下发 ZERO 帧
模拟器回传 20 帧 task     ->  /task_status 收到 20 帧，内容正确
```

## 增删改一个通讯包

```
1. 在 config/usart_packets.yaml 的 tx（或 rx）下加一个条目
2. 重启节点（不用重新编译）
3. 单片机那边同步帧头/长度/CRC 配置
```

字段缺失、类型错、帧头重复、`length % field_width != 0` 都会在启动时明确报错并跳过该包。

## 数据编解码

`usart.hpp` 提供了不依赖 ROS 的 POD ↔ 字节工具：

```cpp
#include "ros2_universal_serial/usart.hpp"

struct Cmd { int16_t a; int16_t b; };      // 等宽 POD

Cmd cmd{0x1122, 0x3344};
std::vector<uint8_t> payload;

// 模板参数 W = 单个字段宽度
usart::to_bytes<Cmd, sizeof(int16_t)>(cmd, payload, true);   // 大端 -> 11 22 33 44
usart::from_bytes<Cmd, sizeof(int16_t)>(payload, cmd, true);  // 反过来
```

> **约束**：`to_bytes` 按 `W` 分块翻转，要求结构体是 **N 个等宽字段**（如全是 int16）。
> 不等宽字段（`uint8 + int16`）会有对齐填充和字段宽度差异问题，请改用逐字段编码。
> 默认 `W = sizeof(T)`，此时等价于单个标量，总是正确的。

节点里 `big_endian: true` 时，会对整个 payload 按 `field_width` 分块翻转（主机小端 ↔ 网络大端）。

## 线程模型（可配置）

| 配置 | 默认 | 线程数（实测） | 说明 |
|---|---|---|---|
| `threads.executor` | `3` | 执行器 3 个 | `1` 时退化为单线程，接近传统节点 |
| `threads.io` | `2` | ASIO 2 个 | 串口异步读 |
| `threads.tx` | `true` | TX 1 个 | `false` 时在回调里直接写 |

实测三种组合（同一台机器，含 DDS 内部线程）：

| 配置 | 进程线程数 | 收发 |
|---|---|---|
| 默认 `executor=3 io=2 tx=独立` | **16** | ✅ |
| `executor=1 io=1 tx=独立` | **13** | ✅ |
| `executor=1 io=1 tx=回调内` | **12** | ✅ |

> 纯 ROS 节点基线是 11 个（DDS 内部线程占绝大多数），所以业务线程实际只有 1~5 个。
>
> ⚠️ `threads.executor: 1` + `drop_policy: block` 会卡住看门狗定时器，不建议同时用。
> ⚠️ `threads.tx: false` 时 `block` 策略无意义（写就在回调里），节点会自动降级为 `drop_oldest` 并告警。

### 数据流

```
业务话题回调 ──入队──> [发送队列]（互斥锁）
                          │
                     TX 线程（唯一写串口者，保证顺序）
                          │
                        串口
                          │
                 ASIO IO 线程 ×2 ──> 拆帧 ──> 按帧头分发到各 rx 话题
```

- 订阅回调只入队，不碰串口，持锁时间微秒级
- TX 单线程写，帧之间不会交织
- `drop_policy: block` 时阻塞的是订阅回调，节点用 `MultiThreadedExecutor(3)` 保证定时器和服务不受影响
- 析构顺序：置 `running_=false` → 唤醒条件变量 → `join` TX 线程 → 关串口

## 运行监控

`/serial_status`（`ros2_universal_serial/msg/SerialStatus`）每秒发布：

| 字段 | 含义 |
|---|---|
| `tx_frames` / `tx_rate_hz` | 累计发送帧数 / 当前帧率 |
| `tx_dropped` / `tx_rejected` / `tx_drop_rate` | 队列满丢弃/拒绝/丢包率 |
| `tx_queue_depth` | 当前队列长度 |
| `tx_would_block` | 写入 EAGAIN 次数（下游慢） |
| `rx_frames` / `rx_rate_hz` | 累计接收帧数 / 当前帧率 |
| `rx_crc_errors` / `rx_error_rate` | CRC 错误数 / 错误率 |
| `rx_bytes` | 累计读到的字节数 |

同时每秒打一行日志：

```
TX 100 帧/s (累计 300 丢 0 拒 0 队列 0) | RX 100 帧/s (累计 300 CRC错 0 序号缺口 0 未知字节 0)
```

## 测试

```bash
bash tools/test_serial.sh
```

用 socat 造虚拟串口，覆盖三种 CRC 的组帧与拆帧，不需要真硬件。

实测（虚拟串口）：

| 项目 | 结果 |
|---|---|
| 10 路 TX + 10 路 RX 并发 | 300/300 帧，零丢失 |
| 混合 CRC（0/1/2） | 与独立 Python 实现逐字节一致 |
| 混合字节序 | 主机序 ↔ 线上字节互转正确 |
| 持续发送不丢包 | TX 1588/1588，RX 1588/1588 |
| 坏 CRC 帧 | 丢弃并计入 `rx_crc_errors` |
| 序号缺口 | 计入 `rx_seq_gaps` |
| 下游阻塞时退出 | 0.11 s，不卡死 |

### 线程配置实测

| 配置 | 进程线程数 | 收发 |
|---|---|---|
| `executor=3 io=2 tx=true`（默认） | 16 | ✅ |
| `executor=1 io=1 tx=true` | 13 | ✅ |
| `executor=1 io=1 tx=false` | 12 | ✅ |

> 纯 ROS 节点基线 11 个线程（DDS 内部占大头），业务线程实际只有 1~5 个。

### 端到端：兼容 408lib/ROS_Bridge

用对方仓库自带的 `pty_sim.py` 当 STM32 模拟器，虚拟串口跑通完整链路
（`usart_node` + `examples/twist_adapter`）：

```
帧格式      FC 41 0C sn <3×float32> crc8(payload) FD   逐字节一致
速度下发    vx=+0.50 wz=+1.20  ->  模拟器 CMD  vx=+0.500 wz=+1.200
限幅        vx=+5.00 wz=+9.00  ->  限幅为     vx=+1.000 wz=+3.000
超时零速    停发 cmd_vel 0.5s  ->  自动连续下发 ZERO 帧
任务回传    模拟器 20 帧        ->  /task_status 收到 20 帧，内容正确
```

模拟器自己做的 CRC 与帧尾校验全部通过。

### 带宽上限参考（8N1，每字节 10 bit）

| 波特率 | 6 字节帧 | 10 字节帧 | 34 字节帧 |
|---|---|---|---|
| 115200 | 1920 帧/s | 1152 帧/s | 339 帧/s |
| 460800 | 7680 | 4608 | 1355 |
| 921600 | 15360 | 9216 | 2711 |

建议留 30% 余量。软件层实测可跑到约 20000 帧/秒，瓶颈永远在串口线。

## 已知限制

- **数据位固定 8**，`serial_driver` 不提供配置接口
- **长度写死在配置里**，不支持变长包（变长请把长度放进 payload 首字节自行解析）
- **编解码只支持等宽 POD 结构体**，不等宽请逐字段编码
- **不支持运行时增删包**，改配置后需重启节点
- 帧里默认没有长度字节，**收发两端配置必须一致**
- `threads.executor: 1` 时 `drop_policy: block` 会卡住看门狗定时器，不建议同用
- `threads.tx: false` 时发送会阻塞 ROS 回调（与原版节点同样的取舍）

## License

Apache-2.0
