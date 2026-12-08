# 接入 408lib/ROS_Bridge（示例）

把原项目的 `serial_driver_node` 换成「`usart_node` + `bridge_adapt`」，**STM32 固件一行不用改**。

## 为什么需要这个适配节点

| | 原 `serial_driver_node` | `usart_node` |
|---|---|---|
| 下发入口 | `/cmd_vel`（`geometry_msgs/Twist`） | `/cmd_vel_bytes`（字节） |
| 上传出口 | `/task_status`（`TaskStatus`） | `/task_status_bytes`（字节） |
| 安全逻辑 | 限幅 / 超时零速 / 心跳 | 无（框架不管业务） |

`usart_node` 只搬字节，所以需要 `bridge_adapt` 补上消息转换和安全逻辑。

链路：

```
/cmd_vel (Twist)
   ↓ bridge_adapt：限幅 + 超时零速
/cmd_vel_bytes
   ↓ usart_node：FC 41 <len> <seq> <3×float32> <crc8> FD
串口
```

## 编译

本示例目录带 `COLCON_IGNORE`，不会被主工作区扫描（因为它依赖私有的
`serial_driver_interfaces` 包）。

```bash
# 1. 先编译依赖包（来自 408lib/ROS_Bridge）
mkdir -p ~/rb_ws/src
ln -s /path/to/ROS_Bridge/serial_driver_interfaces ~/rb_ws/src/
cd ~/rb_ws && colcon build && source install/setup.bash

# 2. 编译本示例
mkdir -p ~/adapt_ws/src
cp -r examples/twist_adapter ~/adapt_ws/src/usart_bridge_adapt
rm ~/adapt_ws/src/usart_bridge_adapt/COLCON_IGNORE
cd ~/adapt_ws && colcon build && source install/setup.bash
```

## 运行

```bash
ros2 launch usart_bridge_adapt bridge.launch.py port:=/dev/ttyACM0
```

或者分开起：

```bash
ros2 run ros2_universal_serial usart_node --ros-args \
  --params-file <ros2_universal_serial>/share/ros2_universal_serial/config/ros_bridge_compat.yaml

ros2 run usart_bridge_adapt bridge_adapt
```

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `max_linear_x` | `1.0` | 前进/后退限幅 (m/s) |
| `max_linear_y` | `1.0` | 横移限幅 (m/s) |
| `max_angular_z` | `3.0` | 转向限幅 (rad/s) |
| `cmd_timeout` | `0.5` | 多久没收到 `/cmd_vel` 就发零速 (秒) |
| `zero_resend_period` | `0.5` | 超时期间零速重发周期 (秒) |
| `cmd_vel_topic` | `/cmd_vel` | 订阅的速度话题 |
| `task_status_topic` | `/task_status` | 发布的任务状态话题 |

## 实测结果

用 408lib/ROS_Bridge 自带的 `pty_sim.py` 当 STM32 模拟器，虚拟串口跑通：

```
测试 1：Twist -> 串口
  下发 vx=+0.50 wz=+1.20  ->  模拟器收到 CMD vx=+0.500 wz=+1.200
  下发 vx=+5.00 wz=+9.00  ->  限幅后 CMD vx=+1.000 wz=+3.000

测试 2：超时零速
  发一帧 vx=0.3 后静默  ->  模拟器连续收到 ZERO 帧

测试 3：任务状态回传
  模拟器回传 20 帧  ->  /task_status 收到 20 帧，task_id=7 status=2 code=0
```

模拟器自己做的 CRC 和帧尾校验全部通过。

## 注意

- **波特率**：原项目默认 `921600`，`ros_bridge_compat.yaml` 里也是；虚拟串口测试用的是 115200，改成实机时注意核对。
- **`serial_stm32` 那套协议（0x21/0x22）** 与本示例不同，需要另配一份 YAML。
- 同一串口同一时间只能被一个进程打开。
