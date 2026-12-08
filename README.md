# ros2_universal_serial

配置驱动的 ROS 2 串口通讯框架，拆成**两层节点**：

```
业务话题 ──[pack_node]──> /message_tx ──[serial_node]──> 串口
业务话题 <─[pack_node]── /message_rx <─[serial_node]──< 串口
```

- **`serial_node`**：只管帧和串口。组帧、拆帧、CRC、序列号、线程、队列、重连、统计。
- **`pack_node`**：只管话题和 payload。业务话题 ↔ 字节，长度按消息实际大小自动算。

加一个通讯包只改 YAML，不用改代码；串口层不知道任何业务话题，业务层不碰串口。

## 特性

| 能力 | 说明 |
|---|---|
| **两层解耦** | 串口层不懂业务，业务层不碰串口，各自可单独重启/替换 |
| **payload 长度自动** | 直接取话题消息的实际字节数，帧里的长度字节由 `serial_node` 写入 |
| **配置驱动** | 增删一个通讯包 = 改两个 YAML 条目 |
| **帧信封可配** | `len` / `seq` 开关与顺序、可选帧尾，能逐字节复现别的协议 |
| **四种校验可选** | `0` 无 / `1` CRC8-ATM / `2` CRC16-MODBUS / `3` CRC8-Dallas，每包独立 |
| **校验范围可选** | `crc_range: all` 整帧 / `payload` 只算 payload |
| **大小端可配** | 业务层用 `usart.hpp` 的 `to_bytes` 按字段宽度翻转 |
| **线程数可配** | `threads.executor` / `threads.io` / `threads.tx` |
| **背压策略** | `drop_oldest` 保实时 / `block` 不丢帧 / `error` 暴露问题 |
| **运行监控** | `/serial_status` 每秒发布收发频率、丢包率、CRC 错误率 |
| **断线自愈** | 打不开自动重试；写入 EAGAIN 退让重试不断链 |
| **可干净退出** | 析构停线程、关串口，Ctrl+C 不卡死 |

## 帧格式

帧信封（`serial_params.yaml` 的 `frame` 段）决定帧长什么样：

```
┌───────┬───────┬─────────┬───────────────┬──────────┬────────┐
│ head1 │ head2 │ [len]   │    payload    │   crc    │ [end]  │
│  1B   │  1B   │ [seq]   │  长度自动        │ 0/1/2 B  │ [1B]   │
└───────┴───────┴─────────┴───────────────┴──────────┴────────┘
```

| 配置 | 含义 |
|---|---|
| `frame.seq` | 帧里是否带序列号（默认 `true`） |
| `frame.len` | 帧里是否带长度字节（默认 `true`，**变长 payload 必须开**） |
| `frame.order` | 两者都开时谁在前：`seq_len` / `len_seq`（默认） |
| `frame.tx_end` / `frame.rx_end` | 帧尾字节，`0` = 不加 |

三种典型信封（实测，payload = `11 22`）：

| 配置 | 帧 |
|---|---|
| `seq: true, len: false` | `A0 B0 00 11 22 15` |
| `seq: true, len: true, order: seq_len` | `A0 B0 00 02 11 22 EB` |
| `seq: true, len: true, order: len_seq, tx_end: 253` | `FC 41 02 00 11 22 9B FD` |

### 帧示例

以话题 A（`int16 b` + `int16 c`，b=0x1122、c=0x3344）为例，全部为实测抓包。

**① 默认帧：seq + len 都带（变长）**

```
AA 55 04 00 11 22 33 44 0E
│  │  │  │  │  │  │  │  └── CRC8/ATM = 0x0E
│  │  │  │  │  │  └──┴───── c = 0x3344（大端）
│  │  │  │  └──┴─────────── b = 0x1122（大端）
│  │  │  └───────────────── seq = 0（每帧自增）
│  │  └──────────────────── len = 4（自动）
└──┴─────────────────────── 帧头
```

**② 换小端打包**

```
AA 55 04 01 22 11 44 33 28
```

字段顺序不变（b 在前），只是每个字段内部低字节在前。

**③ 再加一个 `int16 d`，长度自动变**

```
AA 55 06 02 11 22 33 44 55 66 31
      ↑           └──┬──┘ └──┬──┘
     len=6        b, c      d
```

业务代码和配置都不用改。

**④ 定长模式（`frame.len: false`）**

```
AA 55 00 11 22 33 44 E4
      ↑  └──────┬─────┘
     seq       payload 固定 4 字节
```

没有长度字节，接收端靠 `rx.<name>.length: 4` 切帧。

**⑤ CRC16/MODBUS**

```
C0 D0 04 00 11 22 33 44 66 A9
                        └──┬──┘
                    CRC16，低字节在前
```

**⑥ 第三方协议：CRC 只算 payload + 帧尾**

```yaml
frame:
  len: true
  order: len_seq
  tx_end: 253      # 0xFD
  rx_end: 237      # 0xED
```
```yaml
      tx:
        velocity:
          head1: 252      # 0xFC
          head2: 65       # 0x41
          crc_type: 3     # CRC8/Dallas
          crc_range: payload
          topic: /cmd_vel_bytes
```

```
FC 41 0C 00 00 00 00 3F 00 00 00 00 9A 99 99 3F 0F FD
│  │  │  │  └──────────────┬──────────────┘  │  └── 帧尾
│  │  │  │            3 × float32             └── CRC8 只算 payload
│  │  │  └── seq
│  │  └───── len = 12
└──┴──────── 帧头（head2 当 type 用）
```

> **接收必须有长度信息**：要么 `frame.len: true`（帧里带），要么每个帧头写 `length: N`（定长）。
> 两者都没有时，节点启动即报错并跳过该帧头：
>
> ```
> [ERROR] rx.demo_state 缺少长度信息：frame.len=false 时必须写 length: N，已跳过
> [ERROR] 接收方向必须有长度信息：要么 frame.len=true，要么每个帧头写 length: N
> ```

### CRC

| crc_type | 算法 | 参数 | 字节数 |
|---|---|---|---|
| 0 | 不校验 | — | 0 |
| 1 | **CRC-8/ATM** | 多项式 `0x07`，初值 `0x00` | 1 |
| 2 | **CRC-16/MODBUS** | 多项式 `0xA001`（反射），初值 `0xFFFF`，低字节在前 | 2 |
| 3 | **CRC-8/Dallas-Maxim** | 多项式 `0x31`（反射 `0x8C`），初值 `0x00` | 1 |

覆盖范围由 `crc_range` 决定：`all`（默认，`head..payload`）或 `payload`（只算 payload）。

## 目录结构

```
ros2_universal_serial/
├── include/ros2_universal_serial/
│   └── usart.hpp              # 帧编解码 + 拆帧器 + POD<->字节（不依赖 ROS）
├── src/
│   ├── serial_node.cpp        # 串口层
│   └── pack_node.cpp          # 业务层
├── msg/
│   ├── MessageTx.msg          # 业务层 -> 串口层
│   ├── MessageRx.msg          # 串口层 -> 业务层
│   └── SerialStatus.msg       # 运行状态
├── config/
│   ├── serial_params.yaml     # 串口 + 帧信封 + 接收帧头表
│   └── pack_topics.yaml       # 业务话题 <-> 帧头
├── launch/universal_serial.launch.py
├── tools/test_serial.sh       # 免硬件自测
├── package.xml
└── CMakeLists.txt
```

## 快速开始

```bash
cd ~/Desktop/ROS2_Code/ros2_universal_serial
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

# 起两个节点
ros2 launch ros2_universal_serial universal_serial.launch.py port:=/dev/ttyUSB0
```

或者分开起：

```bash
ros2 run ros2_universal_serial serial_node --ros-args \
  --params-file install/ros2_universal_serial/share/ros2_universal_serial/config/serial_params.yaml

ros2 run ros2_universal_serial pack_node --ros-args \
  --params-file install/ros2_universal_serial/share/ros2_universal_serial/config/pack_topics.yaml
```

启动日志：

```
serial_node 启动: 1 个 RX 帧头 | 信封: seq=有 len=有 order=len,seq | 线程: io=2 tx=独立
  RX C0 D0 len=变长 crc=2 range=all
pack_node 启动: 1 个 TX 话题, 1 个 RX 话题
  TX AB BA demo_cmd   -> /demo_cmd
  RX C0 D0 demo_state -> /demo_state
```

发一帧：

```bash
ros2 topic pub -r 10 /demo_cmd std_msgs/msg/UInt8MultiArray "{data: [1,2,3,4]}"
# 串口写出: AB BA 04 00 01 02 03 04 <crc16>
#              ↑len ↑seq
```

## 配置

### `config/serial_params.yaml`（串口层）

```yaml
/serial_node:
  ros__parameters:
    port: /dev/ttyUSB0
    baudrate: 115200
    parity: none              # none / odd / even
    stop_bits: 1              # 1 / 15(=1.5) / 2
    flow_control: none        # none / hardware / software
    reconnect_interval: 2.0

    frame:
      seq: true
      len: true               # 变长 payload 必须打开
      order: len_seq
      tx_end: 0
      rx_end: 0

    threads:
      executor: 3
      io: 2
      tx: true

    tx_queue_size: 200
    tx_qos_depth: 100
    drop_policy: drop_oldest

    # 接收帧头表（只列接收方向）
    rx:
      demo_state:
        head1: 192            # 0xC0
        head2: 208            # 0xD0
        length: 0             # 0 = 变长（用帧里的 len 字节）
        crc_type: 2
        crc_range: all
```

| 字段 | 必填 | 说明 |
|---|---|---|
| `head1` / `head2` | ✅ | 接收帧头 |
| `length` | ❌ | `0` 或省略 = 变长；>0 = 定长 |
| `crc_type` | ❌ | 默认 `2` |
| `crc_range` | ❌ | `all`（默认）/ `payload` |

### `config/pack_topics.yaml`（业务层）

```yaml
/pack_node:
  ros__parameters:
    tx_qos_depth: 100
    packets:
      tx:
        demo_cmd:
          head1: 171          # 0xAB
          head2: 186          # 0xBA
          crc_type: 2
          crc_range: all
          topic: /demo_cmd
      rx:
        demo_state:
          head1: 192          # 0xC0
          head2: 208          # 0xD0
          topic: /demo_state
```

| 字段 | 必填 | 说明 |
|---|---|---|
| `head1` / `head2` | ✅ | 帧头，**全局唯一**（tx+rx 合起来不能重复） |
| `topic` | ✅ | 业务话题 |
| `crc_type` | ❌ | 发送方向用，默认 `2` |
| `crc_range` | ❌ | 发送方向用，默认 `all` |

> 接收方向的 `crc_type` / `crc_range` 在 `serial_params.yaml` 里配，因为拆帧校验发生在串口层。

### 四个易错点

1. **十六进制写十进制**：`head1: 171  # 0xAB`。ROS 2 的 YAML 解析器不保证支持 `0xAB`。
2. **变长要开 `frame.len`**：`length: 0` 但 `frame.len: false` 会启动报错并跳过该帧头。
3. **帧头全局唯一**：`pack_node` 里 tx 和 rx 加起来不能重复。
4. **两边都要配**：发送包在 `pack_topics.yaml` 的 `tx`，接收包要在 `pack_topics.yaml` 的 `rx` **和** `serial_params.yaml` 的 `rx` 各写一次。

## 增删一个通讯包

**收**（串口 → 话题）：

```yaml
# 1. config/serial_params.yaml
    rx:
      new_packet:
        head1: 221
        head2: 238
        length: 0
        crc_type: 3
        crc_range: payload

# 2. config/pack_topics.yaml
      rx:
        new_packet:
          head1: 221
          head2: 238
          topic: /new_packet
```

**发**（话题 → 串口）：

```yaml
# config/pack_topics.yaml
      tx:
        new_cmd:
          head1: 187
          head2: 204
          crc_type: 1
          crc_range: all
          topic: /new_cmd
```

改完重启节点，不用重新编译。

## 兼容其它固定格式协议

帧信封的开关可以拼出大多数"定长/变长帧 + 校验"的线协议。例如某协议要求：

```
[head][type][len][seq][payload][crc8(payload)][end]
```

```yaml
frame:
  seq: true
  len: true
  order: len_seq
  tx_end: 253             # 0xFD
  rx_end: 237             # 0xED
```
```yaml
      tx:
        a_packet:
          head1: 252      # 0xFC
          head2: 65       # 0x41（当 type 用）
          crc_type: 3     # Dallas
          crc_range: payload
          topic: /a_packet
```

生成的帧：

```
FC 41 <len> <seq> <payload> <crc8(payload)> FD
```

> 只要协议是「帧头 + 可选 len/seq + payload + CRC + 可选帧尾」，就能靠配置复现。
> 分包、重传、ACK 这类会话层逻辑需要业务层自己实现。

## 数据编解码

`usart.hpp` 提供不依赖 ROS 的 POD ↔ 字节工具，业务层里把消息字段转成 payload：

```cpp
#include "ros2_universal_serial/usart.hpp"

struct Cmd { int16_t a; int16_t b; };      // 等宽 POD

Cmd cmd{0x1122, 0x3344};
std::vector<uint8_t> payload;

usart::to_bytes<Cmd, sizeof(int16_t)>(cmd, payload, true);   // 大端 -> 11 22 33 44
usart::from_bytes<Cmd, sizeof(int16_t)>(payload, cmd, true);  // 反过来
```

**字段顺序由结构体声明顺序决定**，与 ROS `.msg` 的字段顺序无关，收发两端必须约定一致。

> 约束：`to_bytes` 按 `W` 分块翻转，要求结构体是 **N 个等宽字段**。不等宽请逐字段编码。

## 线程模型

只有 `serial_node` 是多线程的；`pack_node` 是普通单线程节点。

```
业务话题回调 ──入队──> [发送队列]（互斥锁）
                          │
                     TX 线程（唯一写串口者，保证顺序）
                          │
                        串口
                          │
                 ASIO IO 线程 ×2 ──> 拆帧 ──> /message_rx
```

| 配置 | 默认 | 线程数（实测） |
|---|---|---|
| `threads.executor` | `3` | 执行器 3 个（`1` = 单线程 spin） |
| `threads.io` | `2` | ASIO 2 个 |
| `threads.tx` | `true` | TX 1 个（`false` = 回调内直接写） |

实测三种组合（含 DDS 内部线程）：

| 配置 | 进程线程数 | 收发 |
|---|---|---|
| 默认 `executor=3 io=2 tx=true` | 16 | ✅ |
| `executor=1 io=1 tx=true` | 13 | ✅ |
| `executor=1 io=1 tx=false` | 12 | ✅ |

> 纯 ROS 节点基线 11 个线程，业务线程实际只有 1~5 个。
>
> ⚠️ `threads.executor: 1` + `drop_policy: block` 会卡住看门狗定时器，不建议同用。
> ⚠️ `threads.tx: false` 时 `block` 策略无意义，节点自动降级为 `drop_oldest`。

## 运行监控

`/serial_status`（`serial_node` 发布）每秒：

| 字段 | 含义 |
|---|---|
| `tx_frames` / `tx_rate_hz` | 累计发送帧数 / 帧率 |
| `tx_dropped` / `tx_rejected` / `tx_drop_rate` | 队列满丢弃/拒绝/丢包率 |
| `tx_queue_depth` | 当前队列长度 |
| `tx_would_block` | 写入 EAGAIN 次数 |
| `rx_frames` / `rx_rate_hz` | 累计接收帧数 / 帧率 |
| `rx_crc_errors` / `rx_error_rate` | CRC 错误数 / 错误率 |
| `rx_bytes` | 累计字节数 |

日志：

```
TX 100 帧/s (累计 300 丢 0 拒 0 队列 0) | RX 100 帧/s (累计 300 CRC错 0 序号缺口 0 坏帧 0)
```


## 通用框架节点（`uart_node` + `codec_node`）

除了 `serial_node` + `pack_node`，还有一套按标准信封实现的通用框架：

```
业务话题 ──[codec_node]──> /packet_tx ──[uart_node]──> 串口
业务话题 <─[codec_node]── /packet_rx <─[uart_node]──< 串口
```

- **`uart_node`（下游串口节点）**：只做「已经打包好的 id+payload ↔ 帧 ↔ 串口」。
  不感知业务话题、不感知消息类型、**没有任何 Codec**。
- **`codec_node`（上游业务节点）**：只做「业务话题 ↔ payload 字节」。
  不碰串口、不碰帧头、不碰 CRC。

### 帧结构

```
SOF | VERSION | ID | SEQ | LEN | PAYLOAD | CRC
 1B     1B      1B    1B    1B    LEN B    0/1/2B
```

### 运行

```bash
ros2 run ros2_universal_serial uart_node --ros-args \
  -p config_file:=<包>/share/ros2_universal_serial/config/uart.yaml

ros2 run ros2_universal_serial codec_node --ros-args \
  -p config_file:=<包>/share/ros2_universal_serial/config/codec.yaml
```

### 配置

**`config/uart.yaml`（串口节点）**——串口、协议、队列、发送策略：

```yaml
uart:
  serial: {device: /dev/ttyUSB0, baudrate: 115200, parity: none, stop_bits: 1}
  protocol:
    sof: 0xAA
    version: 0x01
    crc: {type: crc8_atm, range: all}
  queues: {tx_capacity: 200, rx_capacity: 200}
  threads: {executor: 3}
  tx_policies:
    - {id: 0x41, policy: latest}    # 速度类只留最新
```

**`config/codec.yaml`（业务节点）**——话题、ID、Codec：

```yaml
uart:
  packets:
    - {name: cmd_vel,   id: 0x41, direction: tx, topic: /cmd_vel,   codec: TwistCodec}
    - {name: telemetry, id: 0x42, direction: rx, topic: /telemetry, codec: BytesCodec}
```

### 内置 Codec

| 名字 | 消息类型 | 布局 |
|---|---|---|
| `TwistCodec` | `geometry_msgs/Twist` | 3 × float32 小端（linear.x, linear.y, angular.z） |
| `BytesCodec` | `std_msgs/UInt8MultiArray` | 字节透传 |

新增数据类型：继承 `TypedCodec<T>`，实现 `pack` / `unpack`，再用
`CodecRegistry::instance().add("名字", 工厂)` 注册，即可在 YAML 里引用。

### 实测

```
/cmd_vel: Twist(vx=0.5, wz=1.2)
  -> 帧: AA 01 41 00 0C 00 00 00 3F 00 00 00 00 9A 99 99 3F F1
         SOF VER ID SEQ LEN <---- 3 × float32 ---->        CRC

串口帧 ID=0x42 -> /telemetry 收到对应字节
坏 CRC 帧 -> 丢弃
```

## 测试

```bash
bash tools/test_serial.sh
```

用 socat 造虚拟串口，启两个节点，覆盖：

| 项目 | 结果 |
|---|---|
| 同一话题发 4 / 9 / 16 字节 | 帧内 `len` 字段自动跟随 |
| 串口回传 4 / 10 字节 | 话题收到的长度随之变化 |
| 坏 CRC 帧 | 丢弃并计入 `rx_crc_errors` |
| 序号缺口 | 计入 `rx_seq_gaps` |
| 10 路 TX + 10 路 RX 并发 | 300/300 帧，零丢失 |
| 混合 CRC（0/1/2/3） | 与独立 Python 实现逐字节一致 |
| 下游阻塞时退出 | 0.11 s，不卡死 |

### 带宽上限参考（8N1，每字节 10 bit）

| 波特率 | 6 字节帧 | 10 字节帧 | 34 字节帧 |
|---|---|---|---|
| 115200 | 1920 帧/s | 1152 帧/s | 339 帧/s |
| 460800 | 7680 | 4608 | 1355 |
| 921600 | 15360 | 9216 | 2711 |

建议留 30% 余量。

## 已知限制

- **数据位固定 8**（`serial_driver` 不提供配置接口）
- **变长 payload 需要 `frame.len: true`**；关掉长度字节就只能定长
- **单帧 payload ≤ 250 字节**
- **编解码只支持等宽 POD 结构体**，不等宽请逐字段编码
- **不支持运行时增删包**，改 YAML 后需重启
- **无 ACK / 重传**，丢帧只能检测不能补救
- **帧头全局唯一**，`pack_node` 里 tx/rx 不能重复
- 未在真硬件上验证（全部用虚拟串口）

## License

Apache-2.0
