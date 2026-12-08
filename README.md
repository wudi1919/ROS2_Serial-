# usart_framework

ROS 2 通用串口通信框架。**一份 YAML 配置驱动整条链路**，新增普通数据包不改代码。

适用于任何需要「ROS 2 话题 ↔ 串口字节」的工程：底盘、机械臂、传感器、PLC。

## 目录

- [快速开始](#快速开始)
- [架构](#架构)
- [帧格式](#帧格式)
- [配置参考](#配置参考)
  - [serial —— 串口](#serial--串口)
  - [protocol —— 帧规则](#protocol--帧规则)
  - [queues —— 队列](#queues--队列)
  - [threads —— 线程](#threads--线程)
  - [tx_policies —— 发送策略](#tx_policies--发送策略)
  - [packets —— 包表](#packets--包表)
- [Codec](#codec)
- [安全保护](#安全保护可选)
- [运行与调试](#运行与调试)
- [在其它工程中复用](#在其它工程中复用)
- [测试](#测试)
- [已知限制](#已知限制)

---

## 快速开始

```bash
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

ros2 launch usart_driver universal_serial.launch.py device:=/dev/ttyUSB0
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

发送一帧：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 1.2}}"
# 串口输出: AA 01 41 00 0C 00 00 00 3F 00 00 00 00 9A 99 99 3F F1
```

---

## 架构

```
业务话题 ──[codec_node]──> /packet_tx ──[uart_node]──> 串口
业务话题 <─[codec_node]── /packet_rx <─[uart_node]──< 串口
```

| 节点 | 职责 | 不知道什么 |
|---|---|---|
| `uart_node` | `id + payload` ↔ 帧 ↔ 串口 | 话题、消息类型、Codec |
| `codec_node` | 业务话题 ↔ payload 字节 | 串口、帧格式、CRC |
| `cmd_vel_guard` | 速度限幅 / 超时零速（可选） | 串口、帧格式 |

六个包，各自单一职责：

| 包 | 内容 | 依赖 ROS |
|---|---|---|
| `usart_crc` | 三种 CRC 算法 | ❌ |
| `usart_protocol` | 帧结构、组帧、拆帧 | ❌ |
| `usart_transport` | 串口打开/读写/关闭 | ❌ |
| `usart_interfaces` | `PacketTx` / `PacketRx` 消息 | ✅ |
| `usart_codec` | 编解码器 + 注册表 | ✅ |
| `usart_driver` | 节点、配置、launch | ✅ |

---

## 帧格式

```
SOF | VERSION | ID | SEQ | LEN | PAYLOAD | CRC
 1B     1B      1B    1B    1B    LEN B    0/1/2B
```

| 字段 | 偏移 | 含义 |
|---|---|---|
| `SOF` | 0 | 帧起始字节，收端靠它同步 |
| `VERSION` | 1 | 协议版本，不符拒帧 |
| `ID` | 2 | 包类型，决定用哪个 Codec、发到哪个话题 |
| `SEQ` | 3 | 序列号，每 ID 独立自增，用于检测丢帧 |
| `LEN` | 4 | PAYLOAD 字节数（0~255），收端靠它切帧 |
| `PAYLOAD` | 5 | 业务数据，由 Codec 编解码 |
| `CRC` | 5+LEN | 校验，覆盖范围可配 |

**所有话题共用一个 SOF 和 VERSION，靠 ID 区分数据包。**

---

## 配置参考

两份配置，各司其职：

| 文件 | 使用的节点 | 管什么 |
|---|---|---|
| `usart_driver/config/uart.yaml` | `uart_node` | 串口、帧规则、队列、线程、发送策略 |
| `usart_driver/config/codec.yaml` | `codec_node` | 包表：ID / 方向 / 话题 / Codec |
| `usart_driver/config/cmd_vel_guard.yaml` | `cmd_vel_guard` | 限幅与超时参数 |

### serial —— 串口

```yaml
uart:
  serial:
    device: /dev/ttyUSB0
    baudrate: 115200
    parity: none
    stop_bits: 1
    reconnect_interval: 2.0
```

| 参数 | 取值 | 默认 | 定义 |
|---|---|---|---|
| `device` | 路径 | `/dev/ttyUSB0` | 串口设备文件 |
| `baudrate` | `9600` `19200` `38400` `57600` `115200` `230400` `460800` `921600` | `115200` | 波特率，**只接受白名单**，写别的启动报错 |
| `parity` | `none` / `odd` / `even` | `none` | 校验位 |
| `stop_bits` | `1` / `2` | `1` | 停止位 |
| `reconnect_interval` | `0 ~ 3600` | `2.0` | 打开失败后的重试间隔（秒） |

> 数据位固定 8，不可配。
> `reconnect_interval: 0` 表示每 500ms（定时器周期）都尝试重开。

### protocol —— 帧规则

```yaml
uart:
  protocol:
    sof: 0xAA
    version: 0x01
    max_payload: 250
    seq_check: false          # true = 检测收发序列号
    crc:
      type: crc8_atm
      range: all
```

| 参数 | 取值 | 默认 | 定义 |
|---|---|---|---|
| `sof` | `0x00 ~ 0xFF` | `0xAA` | **帧起始字节**。组帧时写在第 0 字节；拆帧时靠它滑动匹配同步 |
| `version` | `0x00 ~ 0xFF` | `0x01` | **协议版本**。组帧写在第 1 字节；拆帧时版本不符直接拒帧并计入 `version_errors` |
| `max_payload` | `1 ~ 250` | `250` | **payload 上限**（不是某帧的实际长度）。发端超限丢弃；收端 `LEN > max_payload` 判为无效帧继续同步 |
| `seq_check` | `true` / `false` | `false` | **序列号检测开关**。`true` 时收发两端都按 ID 比对 SEQ，检出丢帧/重复/乱序并计入统计；`false` 时完全不检测、不记账 |
| `crc.type` | 见下表 | `crc8_atm` | **校验算法** |
| `crc.range` | `all` / `payload` | `all` | **校验覆盖范围** |

`crc.type` 可选值：

| 值 | 算法 | 参数 | CRC 字节数 |
|---|---|---|---|
| `none` | 不校验 | — | 0 |
| `crc8_atm` | CRC-8/ATM | poly `0x07`，init `0x00`，不反转 | 1 |
| `crc8_dallas` | CRC-8/Dallas-Maxim | poly `0x31`（反射 `0x8C`），init `0x00` | 1 |
| `crc16_modbus` | CRC-16/MODBUS | poly `0xA001`（反射），init `0xFFFF`，低字节在前 | 2 |

`crc.range` 定义：

| 值 | 覆盖字节 | 特点 |
|---|---|---|
| `all` | `SOF + VERSION + ID + SEQ + LEN + PAYLOAD` | 整帧保护，改任何字节都会被发现 |
| `payload` | 只有 `PAYLOAD` | 帧头被改发现不了，仅兼容老协议用 |

**改这些参数会怎样**（实测）：

```
默认                  AA 01 41 00 0C 00 00 00 3F 00 00 00 00 9A 99 99 3F F1
sof: 0xFC             FC 01 41 00 0C ...                               BC
version: 0x02         AA 02 41 00 0C ...                               BA
crc.type: crc16       AA 01 41 00 0C ...                               A5 44
crc.range: payload    CRC 值不同（不再包含帧头）
```

### queues —— 队列

```yaml
uart:
  queues:
    tx_capacity: 200
    rx_capacity: 200
```

| 参数 | 取值 | 默认 | 定义 |
|---|---|---|---|
| `tx_capacity` | `1 ~ 100000` | `200` | 发送队列深度。满了按策略丢弃（见 `tx_policies`） |
| `rx_capacity` | `1 ~ 100000` | `200` | 接收队列深度。满了丢**最旧**一帧 |

### threads —— 线程

```yaml
uart:
  threads:
    executor: 3
```

| 参数 | 取值 | 默认 | 定义 |
|---|---|---|---|
| `executor` | `1 ~ 8` | `3` | ROS 执行器线程数。`1` 时退化为单线程 spin |

线程模型：

| 线程 | 数量 | 职责 |
|---|---|---|
| ROS Executor | `threads.executor` | 订阅回调、定时器 |
| TX 线程 | 1 | 唯一写串口者，从 TX 队列取帧组帧发送 |
| RX 线程 | 1 | 读串口、拆帧、塞 RX 队列（不发 ROS 消息） |

### tx_policies —— 发送策略

```yaml
uart:
  tx_policies:
    - {id: 0x41, policy: latest}
    - {id: 0x45, policy: fifo}
```

| 字段 | 取值 | 默认 | 定义 |
|---|---|---|---|
| `id` | `0x00 ~ 0xFF` | — | 目标包 ID |
| `policy` | `fifo` / `latest` | `fifo` | `fifo`：所有帧排队按序发；`latest`：同 ID 只保留最新一帧，旧的被覆盖 |

**选择建议**：

| 数据 | 用哪个 | 原因 |
|---|---|---|
| 速度指令 `/cmd_vel` | `latest` | 只要最新值，旧值没意义 |
| 事件/动作指令（抓取、复位） | `fifo` | 不能丢，顺序必须保留 |
| 状态回传（发送方向） | `fifo` | 一般需要完整序列 |

### packets —— 包表

```yaml
# codec.yaml
uart:
  packets:
    - name: cmd_vel
      id: 0x41
      direction: tx
      topic: /cmd_vel
      codec: TwistCodec
      qos_depth: 10
```

| 字段 | 必填 | 取值 | 定义 |
|---|---|---|---|
| `name` | ✅ | 字符串 | 名称，仅用于日志和报错定位 |
| `id` | ✅ | `0x00 ~ 0xFF` | 包 ID，**全局唯一**，重复启动报错 |
| `direction` | ✅ | `tx` / `rx` | `tx`：订阅话题→编码→发串口；`rx`：收帧→解码→发布话题 |
| `topic` | ✅ | 以 `/` 开头的字符串 | 业务话题名 |
| `codec` | ✅ | 已注册的 Codec 名 | 决定消息类型与字节布局 |
| `qos_depth` | ❌ | `1 ~ 1000`，默认 `10` | ROS 订阅/发布 QoS 深度 |

---

## Codec

### 内置

| 名字 | 消息类型 | 布局（小端） | 长度 |
|---|---|---|---|
| `TwistCodec` | `geometry_msgs/Twist` | linear.x, linear.y, angular.z | 12 |
| `BytesCodec` | `std_msgs/UInt8MultiArray` | 字节透传 | 任意 |

### 新增一个 Codec

四步，前两步写代码，后两步配置：

**① 写类**（`usart_codec/include/usart_codec/builtin_codecs.hpp`）

```cpp
class MyCodec : public TypedCodec<my_msgs::msg::MyMsg>
{
public:
  const char * name() const override {return "MyCodec";}

protected:
  std::vector<uint8_t> pack(const my_msgs::msg::MyMsg & m) override {
    std::vector<uint8_t> out;
    put_f32_le(out, m.a);
    put_f32_le(out, m.b);
    return out;
  }

  bool unpack(const std::vector<uint8_t> & p, my_msgs::msg::MyMsg & m) override {
    if (p.size() != 8) {return false;}     // 长度不对必须拒绝
    m.a = get_f32_le(p, 0);
    m.b = get_f32_le(p, 4);
    return true;
  }
};
```

**② 注册**（`usart_codec/src/builtin_codecs.cpp`）

```cpp
const bool g_reg_my =
  (CodecRegistry::instance().add("MyCodec", [] {return std::make_shared<MyCodec>();}), true);
```

同时在 `ensure_builtin_registered()` 里引用一下，防止静态库被链接器丢弃：

```cpp
void ensure_builtin_registered() { (void)g_reg_twist; (void)g_reg_bytes; (void)g_reg_my; }
```

**③ 编译**

```bash
colcon build --packages-select usart_codec
```

**④ 配置** `codec.yaml` 里写 `codec: MyCodec`。

---

## 安全保护（可选）

机器人场景建议开启：

```
/cmd_vel ──[cmd_vel_guard]──> /cmd_vel_safe ──> codec_node ──> 串口
```

```bash
ros2 launch usart_driver universal_serial.launch.py safety:=true
```

同时把 `codec.yaml` 里 `cmd_vel` 的 `topic` 改成 `/cmd_vel_safe`。

| 参数 | 取值 | 默认 | 定义 |
|---|---|---|---|
| `input_topic` | 字符串 | `/cmd_vel` | 订阅的原始速度话题 |
| `output_topic` | 字符串 | `/cmd_vel_safe` | 限幅后的输出话题 |
| `max_linear_x` | `> 0` | `1.0` | 前进/后退限幅 (m/s) |
| `max_linear_y` | `> 0` | `1.0` | 横移限幅 (m/s) |
| `max_angular_z` | `> 0` | `3.0` | 转向限幅 (rad/s) |
| `cmd_timeout` | `>= 0` | `0.5` | 多久没收到指令就发零速（秒）；`0` 关闭看门狗 |
| `zero_resend_period` | `>= 0` | `0.5` | 超时期间零速重发周期（秒） |

三个行为：

| 行为 | 触发条件 | 效果 |
|---|---|---|
| 限幅 | 输入超过上限 | 输出被裁到上限，WARN 日志 |
| 超时零速 | `cmd_timeout` 内无消息 | 输出 `(0,0,0)` |
| 零速心跳 | 超时持续 | 每 `zero_resend_period` 重发一次零速 |

---

## 运行与调试

### 运行参数

| 参数 | 适用节点 | 定义 |
|---|---|---|
| `config_file` | 全部 | YAML 路径，**必填** |
| `device` | `uart_node` | 覆盖 YAML 里的串口设备 |
| `baudrate` | `uart_node` | 覆盖 YAML 里的波特率 |

```bash
ros2 run usart_driver uart_node --ros-args \
  -p config_file:=/path/uart.yaml -p device:=/dev/ttyACM0 -p baudrate:=921600
```

### launch 参数

| 参数 | 默认 | 定义 |
|---|---|---|
| `uart_config` | 包内默认 | 串口层配置路径 |
| `codec_config` | 包内默认 | 业务层配置路径 |
| `guard_config` | 包内默认 | 安全保护配置路径 |
| `safety` | `false` | 是否启动 `cmd_vel_guard` |
| `device` | YAML 值 | 串口设备 |
| `baudrate` | YAML 值 | 波特率 |

### 状态日志

`uart_node` 每秒输出一行：

```
TX 100 帧 (丢 0 替换 12 写错 0 队列 0) | RX 98 帧 (CRC错 0 长度错 0 重同步 0 队列丢 0)
```

| 字段 | 含义 | 增长说明 |
|---|---|---|
| `TX 帧` | 成功发出的帧数 | — |
| `丢` | 队列满被丢弃的帧 | 发得比串口快，加大 `tx_capacity` 或降低发送频率 |
| `替换` | `latest` 策略覆盖的帧 | 正常，说明策略生效 |
| `写错` | 串口写失败次数 | 串口掉了或对端断开 |
| `队列` | 当前 TX 队列长度 | 持续非零说明串口发送跟不上 |
| `RX 帧` | 成功解析并发出的帧 | — |
| `CRC错` | 校验失败帧数 | 波特率/接线/两端 CRC 配置不一致 |
| `长度错` | `LEN > max_payload` 次数 | 对端帧格式和本端不一致 |
| `重同步` | 为找帧头滑过的字节 | 偶发正常；持续增长说明 SOF 配错或波特率不对 |
| `队列丢` | RX 队列满丢弃数 | 消费太慢，加大 `rx_capacity` |

`codec_node` 每秒也会输出一行（无流量时不打印）：

```
TX 12 帧 (编码失败 0) | RX 10 帧 (未知ID 1 解码失败 1)
```

| 字段 | 含义 | 判断 |
|---|---|---|
| `TX 帧` | 编码后发给串口层的帧数 | — |
| `编码失败` | Codec 编码异常数 | 正常恒为 0 |
| `RX 帧` | 解码成功并发到话题的帧数 | — |
| `未知ID` | 收到的 ID 不在 `codec.yaml` 里 | 对端发了没配置的包 |
| `解码失败` | Codec 拒绝（通常是长度不对） | 两端字段布局不一致 |

开启 `seq_check: true` 后，`uart_node` 日志会多出一段：

```
... | SEQ 缺口 1 重复 1 乱序 1 | TX SEQ异常 0
```

| 字段 | 含义 | 判断 |
|---|---|---|
| `SEQ 缺口` | 跳号次数（中间少了帧） | 对端丢帧或串口丢字节 |
| `SEQ 重复` | 收到重复 SEQ | 对端重发或回环叠加 |
| `SEQ 乱序` | SEQ 回退 | 对端多线程写同一串口，或帧被拼接错 |
| `TX SEQ异常` | 本端发出的 SEQ 不连续 | 正常恒为 0；非 0 说明内部有 bug |

> `seq_check: false`（默认）时这段日志不会出现，也没有任何检测开销。

SEQ 判定规则（8 位循环）：

```
seq == last + 1          正常
seq == last              重复
(last+1 .. last+127)     缺口（跳号）
(last+128 .. last-1)     乱序（回退）
```

### 配置错误示例

启动即报错退出，不会带病运行：

```
[FATAL] 配置加载失败: serial.baudrate=12345 不支持，可选：9600/19200/.../921600
[FATAL] 配置加载失败: serial.stop_bits=3 只支持 1 或 2
[FATAL] 配置加载失败: protocol.max_payload=300 超出范围 [1, 250]
[FATAL] 配置加载失败: threads.executor=0 超出范围 [1, 8]
[FATAL] 配置加载失败: crc.type=crc32 只支持 none/crc8_atm/crc16_modbus/crc8_dallas
[FATAL] 配置加载失败: packet id 65 重复：cmd_vel 与 cmd_vel2
[FATAL] 配置加载失败: codec "TwistCodec" 未注册，已注册：BytesCodec TwistCodec
[FATAL] 配置加载失败: packet a.topic="cmd_vel" 必须是以 / 开头的绝对话题名
[FATAL] 配置加载失败: packet a.qos_depth=0 超出范围 [1, 1000]
```

### 排查顺序

话题没数据时按这个顺序查：

1. **串口打开了吗** — 日志有 `串口已打开` 吗
2. **字节在动吗** — `RX` 计数是否增长
3. **CRC 错在涨吗** — 涨说明两端 CRC 配置不一致
4. **重同步在涨吗** — 涨说明 `sof` 或 `version` 配错，或波特率不对
5. **ID 对得上吗** — 对端发的 ID 在 `codec.yaml` 里有吗
6. **Codec 报解码失败吗** — 看 `解码失败（N 字节）` 日志，通常是长度不对

---

## 在其它工程中复用

| 只需要 | 依赖 |
|---|---|
| CRC 算法 | `usart_crc` |
| CRC + 帧解析 | `usart_crc` + `usart_protocol` |
| 再加串口 | `+ usart_transport` |
| 完整节点 | `+ usart_codec` + `usart_interfaces` + `usart_driver` |

前三个包不含任何 ROS 头文件：

```cmake
find_package(usart_protocol REQUIRED)
target_link_libraries(mynode usart_protocol::usart_protocol)
```

```cpp
usart_protocol::ProtocolManager pm(cfg);
auto bytes = pm.build({.id = 0x41, .payload = data});
auto r = pm.feed(buf, n);       // 不需要 ROS 也能拆帧
```

---

## 测试

### 单元测试

```bash
colcon test --packages-select usart_crc usart_protocol usart_codec
colcon test-result --verbose
```

| 包 | 用例 | 覆盖 |
|---|---|---|
| `usart_crc` | 8 | 三种算法与独立参照实现对比、空输入、长度表、字符串映射 |
| `usart_protocol` | 12 | 往返、粘包、半包、逐字节、重同步、CRC 错恢复、版本不符、超长 LEN、四种 CRC、payload-only、空 payload、reset |
| `usart_codec` | 6 | Twist 字节布局、往返、长度错误拒绝、BytesCodec、注册表 |

测试**不依赖串口和硬件**，用独立实现算 CRC 做交叉验证。

### 端到端测试（虚拟串口）

```bash
bash usart_driver/tools/test_uart.sh
```

用 socat 造虚拟串口，起两个节点验证：TX 组帧、RX 解包、坏 CRC 丢弃。

### 回环测试（真实硬件）

把串口的 **TX 和 RX 短接**，发出去的数据会原样收回来，用来验证真实链路：

```bash
bash usart_driver/tools/test_loopback.sh /dev/ttyACM1 115200
```

用两份回环配置：

```yaml
# usart_driver/config/loopback/uart.yaml
serial: {device: /dev/ttyACM1, baudrate: 115200}

# usart_driver/config/loopback/codec.yaml
packets:
  - {name: loop_tx, id: 0x41, direction: tx, topic: /loop_tx, codec: BytesCodec}
  - {name: loop_rx, id: 0x41, direction: rx, topic: /loop_rx, codec: BytesCodec}
```

> 同一个 ID 可以同时出现在 tx 和 rx 里（路由按方向分开），这是回环测试的前提。

输出：

```
设备 /dev/ttyACM1 @ 115200: 打开成功
    长度  结果     耗时
     0  PASS   49 ms
     1  PASS   39 ms
     4  PASS   40 ms
    12  PASS   39 ms
    32  PASS   39 ms
   100  PASS   40 ms
   250  PASS   40 ms

TX 7 帧 (丢 0 替换 0 写错 0 队列 0) | RX 7 帧 (CRC错 0 长度错 0 重同步 0 队列丢 0)
RESULT: 全部通过
```

**排查提示**：

- 帧数翻倍（TX 比发送次数多）→ 有**残留的旧节点进程**在往同一话题发，用 `pgrep -cx codec_node` 检查
- 打开失败 → 设备被别的程序占用，或设备名变了（`ls /dev/ttyACM*`）
- J-Link VCOM 用 115200；尝试 921600 会让它重新枚举、端口消失

---

## 已知限制

- 数据位固定 8
- 单帧 payload ≤ 250 字节（`LEN` 是 1 字节）
- 无 ACK / 重传，丢帧只能统计不能补
- 不支持 YAML 热更新，改完需重启
- 一个节点实例只开一个串口；要接多个串口就起多份，配不同 `device` 和话题

## 验证状态

| 项 | 状态 |
|---|---|
| 单元测试（29 用例） | ✅ 全部通过 |
| 虚拟串口端到端 | ✅ 通过 |
| **真实串口回环（115200）** | ✅ 通过，7 种长度原样返回，零错误 |
| 高波特率（921600） | ⚠️ 未验证：当前测试用的 J-Link VCOM 不支持该速率 |
| 真实 MCU 对端 | ⚠️ 未验证：需要下位机配合 |

## License

Apache-2.0
