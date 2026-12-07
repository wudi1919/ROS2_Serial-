# ros2_universal_serial

通用 ROS 2 串口通讯功能包。分成两层：

- **`serial_node`**：传输层。`/message_Tx` → 串口字节，串口字节 → `/message_Rx`
- **`pack_node`**：协议层。业务话题 ↔ `MessageTx` / `MessageRx`

## 结构

```
ros2_universal_serial/          ← 包根目录同时是 colcon 工作区根
├── msg/
│   ├── MessageTx.msg          # 发送帧描述
│   └── MessageRx.msg          # 接收帧描述
├── include/ros2_universal_serial/pack_node.hpp
├── src/
│   ├── serial_node.cpp        # 串口节点：收发各一个独立线程
│   └── pack_node.cpp          # 打包节点：业务话题 ↔ 帧
├── launch/universal_serial.launch.py
├── config/
│   ├── serial_params.yaml     # 串口参数
│   └── pack_topics.yaml       # 话题↔帧 映射
├── tools/test_serial.sh       # 免硬件自测
├── package.xml
└── CMakeLists.txt
```

## 线上帧格式（没有 length 字节）

```
┌───────┬───────┬───────────────┬──────────┐
│ head1 │ head2 │    payload    │   crc    │
│  1B   │  1B   │   N 字节      │ 0/1/2 B  │
└───────┴───────┴───────────────┴──────────┘
```

| crc_type | 算法 | 参数 |
|---|---|---|
| 0 | 不校验 | — |
| 1 | **CRC-8/ATM** | 多项式 `0x07`，初值 `0x00`，不反转 |
| 2 | **CRC-16/MODBUS** | 多项式 `0xA001`（反射），初值 `0xFFFF`，低字节在前 |

CRC 覆盖 `head1 + head2 + payload`。

## `length` 的语义（收发一致）

`length` 在话题里，**不写进串口帧**，但是权威值：

- **发送**：帧里放 `length` 个字节，CRC 也算这 `length` 个字节
  - `length < payload.size()` → 告警，只发前 `length` 字节
  - `length > payload.size()` → 报错，丢弃本帧
- **接收**：用参数 `payload_length` 定帧（没配则沿用最近一次发送的 `length`）

帧里没有长度字节，所以接收端**必须**知道每帧多长。


## 统一框架 `usart_node`（推荐新项目用）

所有包共用一套帧结构，**每个包自带帧头**，靠帧头区分类型：

```
┌───────┬───────┬──────┬───────────────┬───────────────┐
│ head1 │ head2 │  seq │    payload    │      crc      │
│  1B   │  1B   │  1B  │   length 字节  │ 0/1/2 字节    │
└───────┴───────┴──────┴───────────────┴───────────────┘
```

| crc_type | 算法 |
|---|---|
| 0 | 不校验 |
| 1 | CRC8（CRC-8/ATM，poly 0x07） |
| 2 | CRC16（CRC-16/MODBUS，低字节在前） |

**加/删/改一个通讯包 = 只改 YAML**（`config/usart_packets.yaml`）：

```yaml
/usart_node:
  ros__parameters:
    port: /dev/ttyUSB0
    baudrate: 115200
    packets:
      tx:
        cmd_a: {head1: 171, head2: 186, length: 4, crc_type: 2, topic: /cmd_a}
        cmd_b: {head1: 171, head2: 187, length: 6, crc_type: 1, topic: /cmd_b}
      rx:
        state_a: {head1: 192, head2: 208, length: 4, crc_type: 2, topic: /state_a}
        state_b: {head1: 193, head2: 209, length: 8, crc_type: 0, topic: /state_b}
```

启动时打印全部包：

```
usart_node 启动: 2 个 TX 包, 2 个 RX 包
  TX AB BA len=4 cmd_a -> /cmd_a
  TX AB BB len=6 cmd_b -> /cmd_b
  RX C0 D0 len=4 state_a -> /state_a
  RX C1 D1 len=8 state_b -> /state_b
```

带类型的包用头文件里的模板工具（不依赖 ROS）：

```cpp
#include "ros2_universal_serial/usart.hpp"

struct MyCmd { int16_t a; int16_t b; };
MyCmd cmd{1, -2};
std::vector<uint8_t> payload;
usart::to_bytes(cmd, payload, true);          // true = 大端
usart::from_bytes<MyCmd>(payload, cmd, true);  // 反序列化
```

框架自带：
- 序列号 `seq`（每包独立计数），接收端统计序号缺口
- 统一 CRC 校验，三种类型可混用
- TX 线程 + 互斥锁 + 队列，保证顺序发送
- `block` / `drop_oldest` / `error` 三种背压策略
- `EAGAIN` 退让重试，下游慢不断链
- 析构时停线程、关串口，可被 Ctrl+C 干净退出
- `/serial_status` 每秒发布收发频率、丢包率、CRC 错误率

## 话题

| 话题 | 类型 | 方向 |
|---|---|---|
| `/message_Tx` | `ros2_universal_serial/msg/MessageTx` | pack_node → serial_node |
| `/message_Rx` | `ros2_universal_serial/msg/MessageRx` | serial_node → pack_node |

业务话题由 `config/pack_topics.yaml` 定义，统一用 `std_msgs/UInt8MultiArray`。

## 编译

```bash
cd ~/Desktop/ROS2_Code/ros2_universal_serial
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

## 运行

```bash
# 两个节点一起起
ros2 launch ros2_universal_serial universal_serial.launch.py port:=/dev/ttyUSB0

# 只起串口节点
ros2 run ros2_universal_serial serial_node --ros-args -p port:=/dev/ttyUSB0

# 只起打包节点
ros2 run ros2_universal_serial pack_node --ros-args --params-file <pack_topics.yaml>
```

## 配置一：串口参数 `config/serial_params.yaml`

数据位**固定 8 位**（`serial_driver` 不支持配置数据位），其余可配：

| 参数 | 默认 | 说明 |
|---|---|---|
| `port` | `/dev/ttyUSB0` | 串口设备 |
| `baudrate` | `115200` | 波特率 |
| `parity` | `none` | `none` / `odd` / `even` |
| `stop_bits` | `1` | `1` / `15`(=1.5) / `2` |
| `flow_control` | `none` | `none` / `hardware` / `software` |
| `reconnect_interval` | `2.0` | 打不开时重试间隔（秒） |
| `frame_head1` | `171` | **接收侧**期望帧头第 1 字节 |
| `frame_head2` | `186` | **接收侧**期望帧头第 2 字节 |
| `crc_type` | `0` | **接收侧**校验类型 |
| `payload_length` | `0` | **接收侧**每帧数据字节数 |
| `rx_headers` | `[]` | **接收侧**多组帧头，扁平数组 `[h1,h2, h1,h2, ...]`；空则用 `frame_head1/2` |
| `tx_queue_size` | `200` | 发送队列深度 |
| `tx_qos_depth` | `32` | 订阅 QoS 深度 |
| `drop_policy` | `drop_oldest` | `drop_oldest` / `block` / `error` |

## 配置二：话题映射 `config/pack_topics.yaml`

嵌套 map，**不用留空槽**，配几个生效几个：

```yaml
/pack_node:
  ros__parameters:
    tx:                       # 业务话题 -> 串口
      cmd_a:                  # 槽位名（随便起）
        topic: /cmd_a
        head1: 171
        head2: 186
        length: 4
        big_endian: false
        crc_type: 0

    rx:                       # 串口 -> 业务话题
      state_a:
        topic: /state_a
        head1: 171
        head2: 186
        length: 4
```

启动时会打印解析结果：

```
pack_node 启动: TX 2 个槽位, RX 1 个槽位
  TX cmd_a   /cmd_a   帧头=AB BA length=4 crc=0 小端
  TX cmd_b   /cmd_b   帧头=AB BA length=6 crc=1 大端
  RX state_a /state_a 帧头=AB BA length=4
```

字段缺失、类型错、话题重名、取值越界都会明确报错并跳过该槽位。

## 线程模型

```
业务话题 → pack_node 回调 → /message_Tx
                                ↓ 入队
                          TX 线程（独占串口写）
                                ↓
                              串口  ──→ ASIO 线程 ×2 → /message_Rx → pack_node → 业务话题
```

- 发送订阅独占 `CallbackGroup`，`MultiThreadedExecutor(3)`，`block` 策略阻塞它不影响定时器
- 写入遇到 `EAGAIN` 会退让重试，不会断开链路

## 丢帧策略

| `drop_policy` | 行为 | 适用 |
|---|---|---|
| `drop_oldest` | 队列满丢最旧 | 实时控制 |
| `block` | 阻塞等空位，**不丢帧** | 数据采集 |
| `error` | 丢弃并报错 | 暴露问题 |

## 带宽上限（8N1，每字节 10 bit）

| 波特率 | 6 字节帧 | 10 字节帧 | 34 字节帧 |
|---|---|---|---|
| 115200 | 1920 | 1152 | 339 |
| 460800 | 7680 | 4608 | 1355 |
| 921600 | 15360 | 9216 | 2711 |

**建议留 30% 余量**。软件层实测可跑到 20000 帧/秒，瓶颈永远在串口线。

## 自测（不用真硬件）

```bash
bash tools/test_serial.sh
```

用 socat 造虚拟串口，覆盖三种 CRC 的组帧与拆帧。

## 已验证（虚拟串口，不接硬件）

| 项目 | 结果 |
|---|---|
| 10 路 TX + 10 路 RX 并发 | 300/300 帧，零丢失 |
| 混合 CRC（0/1/2） | 逐字节与独立 Python 实现一致 |
| 混合字节序（大端/小端） | 主机序与线上字节互转正确 |
| 不丢包（4 路 × 100 Hz × 4 s） | TX 1588/1588，RX 1588/1588 |
| 坏 CRC 帧 | 被丢弃，计入 `rx_crc_errors` |
| 序号缺口 | 统计到 `rx_seq_gaps` |
| 下游阻塞时的优雅退出 | 0.11 s 退出，不卡死 |
