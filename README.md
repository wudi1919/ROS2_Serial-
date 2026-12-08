# ros2_universal_serial

配置驱动的 ROS 2 通用串口框架。**一份 YAML 配置整条链路**，新增普通数据包不改代码。

```
业务话题 ──[codec]──> TX 队列 ──[TX 线程]──> 组帧 ──> 串口
业务话题 <─[codec]── RX 队列 <─[RX 线程]── 拆帧 <── 串口
```

## 目录结构

```
ros2_universal_serial/
├── include/ros2_universal_serial/
│   ├── codec/          codec_base / codec_registry / 4 个内置 Codec
│   ├── protocol/       frame / crc / protocol_manager
│   ├── transport/      serial_port / rx_buffer / tx_buffer
│   ├── ros_interface/  subscriber_manager / publisher_manager / router
│   └── data/           cmd_vel / odom / imu / joint_state 数据结构
├── src/                对应实现 + serial_driver_node.cpp
├── config/
│   └── serial_driver.yaml    ★ 唯一需要改的配置
├── launch/serial_driver.launch.py
├── tools/test_serial_driver.sh
├── package.xml
└── CMakeLists.txt
```

## 帧结构

```
SOF | VERSION | ID | SEQ | LEN | PAYLOAD | CRC
 1B     1B      1B    1B    1B    LEN B    0/1/2B
```

| 字段 | 说明 |
|---|---|
| SOF | 帧起始，默认 `0xAA`，可配 |
| VERSION | 协议版本，默认 `0x01`，可配 |
| ID | 包类型，每包唯一（`0x00`~`0xFF`） |
| SEQ | 序列号，每 ID 独立自增，用于检测丢包 |
| LEN | payload 字节数（0~250），**接收端靠它切帧** |
| CRC | 覆盖范围可配：整帧 / 仅 payload |

**CRC 算法**（`protocol.crc.type`）：

| 值 | 算法 | 参数 |
|---|---|---|
| `none` | 不校验 | — |
| `crc8_atm` | CRC-8/ATM | poly `0x07`，init `0x00` |
| `crc16_modbus` | CRC-16/MODBUS | poly `0xA001`（反射），init `0xFFFF`，低字节在前 |
| `crc8_dallas` | CRC-8/Dallas-Maxim | poly `0x31`（反射 `0x8C`），init `0x00` |

## 快速开始

```bash
cd ~/Desktop/ROS2_Code/ros2_universal_serial
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

# 用包内默认配置启动
ros2 run ros2_universal_serial serial_driver_node --ros-args \
  -p config_file:=$(ros2 pkg prefix ros2_universal_serial)/share/ros2_universal_serial/config/serial_driver.yaml

# 或者用 launch（可覆盖串口）
ros2 launch ros2_universal_serial serial_driver.launch.py device:=/dev/ttyACM0
```

启动日志：

```
serial_driver_node 启动: 1 TX 包, 3 RX 包 | SOF=0xAA VER=0x01 CRC=crc8_atm range=all
  TX ID=0x41 cmd_vel      CmdVelCodec      -> /cmd_vel
  RX ID=0x42 odom         OdomCodec        -> /odom
  RX ID=0x43 imu          ImuCodec         -> /imu/data
  RX ID=0x44 joint_state  JointStateCodec  -> /joint_states
串口已打开: /dev/ttyUSB0 @ 115200
```

试一下收发：

```bash
# 发：Twist -> 12 字节 -> 帧
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 1.2}}"

# 收
ros2 topic echo /odom
```

## 配置怎么用

### 1. 配置文件在哪

```
config/serial_driver.yaml
```

安装后位于 `share/ros2_universal_serial/config/serial_driver.yaml`。

节点**必须**通过参数 `config_file` 指定它：

```bash
ros2 run ros2_universal_serial serial_driver_node --ros-args -p config_file:=/绝对路径/serial_driver.yaml
```

### 2. 完整配置

```yaml
serial_driver:
  # ---------------- 串口 ----------------
  serial:
    device: /dev/ttyUSB0
    baudrate: 115200
    parity: none              # none / odd / even
    stop_bits: 1              # 1 / 2
    reconnect_interval: 2.0   # 打不开时重试间隔（秒）

  # ---------------- 协议 ----------------
  protocol:
    sof: 0xAA                 # 帧起始字节
    version: 0x01             # 协议版本
    max_payload: 250          # 单帧 payload 上限
    crc:
      type: crc8_atm          # none / crc8_atm / crc16_modbus / crc8_dallas
      range: all              # all = SOF..PAYLOAD / payload = 只算 payload

  # ---------------- 队列 / 线程 ----------------
  queues:
    tx_capacity: 200          # 发送队列上限
    rx_capacity: 200          # 接收队列上限
  threads:
    executor: 3

  # ---------------- 包表 ----------------
  packets:
    - name: cmd_vel           # 名称，只用于日志
      id: 0x41
      direction: tx           # tx = 话题->串口 / rx = 串口->话题
      topic: /cmd_vel
      codec: CmdVelCodec      # 必须是已注册的 Codec
      policy: latest          # fifo（默认）/ latest
      qos_depth: 10

    - name: odom
      id: 0x42
      direction: rx
      topic: /odom
      codec: OdomCodec
```

### 3. 字段说明

**串口**

| 字段 | 默认 | 说明 |
|---|---|---|
| `device` | `/dev/ttyUSB0` | 设备路径 |
| `baudrate` | `115200` | 波特率（9600~921600） |
| `parity` | `none` | `none` / `odd` / `even` |
| `stop_bits` | `1` | `1` / `2` |
| `reconnect_interval` | `2.0` | 打开失败的重试间隔 |

**包表**

| 字段 | 必填 | 说明 |
|---|---|---|
| `name` | ✅ | 名称，仅用于日志 |
| `id` | ✅ | 包 ID，**全局唯一**，重复启动即报错 |
| `direction` | ✅ | `tx` / `rx` |
| `topic` | ✅ | 业务话题 |
| `codec` | ✅ | 已注册的 Codec 名，写错启动报错并列出可用项 |
| `policy` | ❌ | `fifo`（默认）保序发送 / `latest` 同 ID 只留最新 |
| `qos_depth` | ❌ | 默认 10 |

### 4. 覆盖单个参数

不用改 YAML，命令行直接覆盖串口参数：

```bash
ros2 run ros2_universal_serial serial_driver_node --ros-args \
  -p config_file:=/path/serial_driver.yaml \
  -p device:=/dev/ttyACM0 \
  -p baudrate:=921600
```

### 5. 配置错误会怎样

启动即报错退出，不会带病运行：

```
[FATAL] 配置加载失败: packet id 65 重复：cmd_vel 与 cmd_vel2
[FATAL] 配置加载失败: packet cmd_vel 的 codec "TwistCodec" 未注册，已注册：CmdVelCodec ImuCodec JointStateCodec OdomCodec
[FATAL] 配置加载失败: packet cmd_vel.direction=tx2 只支持 tx/rx
[FATAL] 配置加载失败: crc.type=crc32 只支持 none/crc8_atm/crc16_modbus/crc8_dallas
```

## 内置 Codec

| 名字 | 消息类型 | 布局（小端） | 长度 |
|---|---|---|---|
| `CmdVelCodec` | `geometry_msgs/Twist` | linear.x, linear.y, angular.z | 12 |
| `OdomCodec` | `nav_msgs/Odometry` | x, y, yaw, vx, wz | 20 |
| `ImuCodec` | `sensor_msgs/Imu` | ax, ay, az, gx, gy, gz | 24 |
| `JointStateCodec` | `sensor_msgs/JointState` | 6 × position | 24 |

全部是 `float32`，显式逐字段编码，**不依赖 struct 内存布局**。

## 新增一个数据包

### 情况 A：已有 Codec，只加一路数据

YAML 加一条即可，**不用重新编译**：

```yaml
    - name: odom2
      id: 0x45
      direction: rx
      topic: /odom2
      codec: OdomCodec
```

### 情况 B：新数据类型

**① 写数据结构** `include/ros2_universal_serial/data/xxx_data.hpp`

```cpp
struct XxxData { float a; float b; };
```

**② 写 Codec** `include/.../codec/xxx_codec.hpp` + `src/codec/xxx_codec.cpp`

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

**③ 注册** `src/codec/codec_registration.cpp`

```cpp
const bool g_reg_xxx =
  (CodecRegistry::instance().add("XxxCodec", [] {return std::make_shared<XxxCodec>();}), true);
```

**④ 重新编译**，然后在 YAML 里用 `codec: XxxCodec`。

## 队列与线程

| 线程 | 数量 | 职责 |
|---|---|---|
| ROS Executor | `threads.executor`（默认 3） | 订阅回调、定时器 |
| TX 线程 | 1 | 唯一写串口者，从 TX 队列取帧组帧发送 |
| RX 线程 | 1 | 读串口、拆帧、塞 RX 队列（**不发 ROS 消息**） |

- RX 队列由 ROS 定时器（1ms）排空并发布，**RX 线程不跑 ROS 回调**
- `fifo`：保序，队列满丢新帧
- `latest`：同 ID 只保留最新一条，适合 `/cmd_vel`
- 关闭顺序：置停止位 → 唤醒队列 → 关闭串口（打断 poll）→ join 线程

实测退出耗时 **0.12 秒**。

## 运行状态

每秒一行日志：

```
TX 100 帧 (丢 0 替换 12 写错 0 队列 0) | RX 98 帧 (CRC错 0 长度错 0 重同步 0 解码错 0 队列丢 0)
```

| 项 | 含义 |
|---|---|
| 丢 | 队列满丢弃数 |
| 替换 | `latest` 策略下被覆盖的帧数 |
| 写错 | 串口写失败次数 |
| 重同步 | 为找帧头滑过的字节数 |
| 解码错 | Codec 拒绝的帧数（通常是长度不对） |

## 测试

```bash
bash tools/test_serial_driver.sh
```

用 socat 虚拟串口，覆盖：

| 项目 | 结果 |
|---|---|
| `/cmd_vel` → 帧 | 结构正确，CRC 校验通过 |
| 帧 → `/odom` | x/wz 数值正确 |
| 帧 → `/imu/data` | az/gz 正确 |
| 帧 → `/joint_states` | 6 关节 |
| 坏 CRC | 丢弃 |
| 长度与 Codec 不符 | 丢弃并计解码错 |

## 已知限制

- **数据位固定 8**（`termios` 只配了 CS8）
- **单帧 payload ≤ 250 字节**（LEN 是 1 字节）
- **无 ACK / 重传**，丢帧只能统计不能补
- **不支持 YAML 热更新**，改完要重启
- 未在真硬件上验证（全部虚拟串口）

## 历史实现

包里还保留着早期两代实现，`serial_driver_node` 是推荐使用的：

| 节点 | 配置 | 说明 |
|---|---|---|
| `serial_node` + `pack_node` | `serial_params.yaml` + `pack_topics.yaml` | 第一代，帧头 `head1+head2` |
| `uart_node` + `codec_node` | `uart.yaml` + `codec.yaml` | 第二代，`PacketTx/PacketRx` 中转 |

## License

Apache-2.0
