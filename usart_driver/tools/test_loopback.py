#!/usr/bin/env python3
"""回环测试：/loop_tx 发出的字节，必须原样出现在 /loop_rx。

需要 TX/RX 短接的回环口。用法:
    python3 test_loopback.py <device> [baudrate]
"""
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray

WS = os.path.expanduser("~/Desktop/ROS2_Code/ros2_universal_serial")
UART = f"{WS}/install/usart_driver/lib/usart_driver/uart_node"
CODEC = f"{WS}/install/usart_driver/lib/usart_driver/codec_node"
CFG_DIR = f"{WS}/usart_driver/config/loopback"

SIZES = (0, 1, 4, 12, 32, 100, 250)


def main():
    device = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM1"
    baud = sys.argv[2] if len(sys.argv) > 2 else "115200"

    uart_cfg = open(f"{CFG_DIR}/uart.yaml").read()
    uart_cfg = uart_cfg.replace("device: /dev/ttyACM1", f"device: {device}")
    uart_cfg = uart_cfg.replace("baudrate: 115200", f"baudrate: {baud}")
    open("/tmp/loopback_uart.yaml", "w").write(uart_cfg)

    uart = subprocess.Popen(
        [UART, "--ros-args", "-p", "config_file:=/tmp/loopback_uart.yaml"],
        stdout=open("/tmp/loopback_uart.log", "w"), stderr=subprocess.STDOUT)
    codec = subprocess.Popen(
        [CODEC, "--ros-args", "-p", f"config_file:={CFG_DIR}/codec.yaml"],
        stdout=open("/tmp/loopback_codec.log", "w"), stderr=subprocess.STDOUT)
    time.sleep(4)

    log = open("/tmp/loopback_uart.log").read()
    opened = "串口已打开" in log
    print(f"设备 {device} @ {baud}: {'打开成功' if opened else '打开失败'}")
    if not opened:
        for l in log.splitlines():
            if "失败" in l:
                print("  " + l.split("]: ")[-1])
        codec.terminate(); codec.wait(timeout=5)
        uart.terminate(); uart.wait(timeout=5)
        return 1

    rclpy.init()
    node = Node("loopback_probe")
    pub = node.create_publisher(UInt8MultiArray, "/loop_tx", 10)
    rx = []
    node.create_subscription(UInt8MultiArray, "/loop_rx",
                             lambda m: rx.append(list(m.data)), 50)

    def spin(sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(node, timeout_sec=0.02)

    spin(2.0)

    ok_all = True
    print(f"{'长度':>6}  {'结果':<6} 耗时")
    print("-" * 40)
    for size in SIZES:
        data = [(i * 13 + size) & 0xFF for i in range(size)]

        # 先把上一轮的延迟消息排空，避免串轮
        spin(0.15)
        rx.clear()

        m = UInt8MultiArray()
        m.data = data
        t0 = time.time()
        pub.publish(m)

        ok = False
        while time.time() - t0 < 1.5:
            rclpy.spin_once(node, timeout_sec=0.02)
            if rx and rx[-1] == data:      # 只认内容相符的那一帧
                ok = True
                break
        dt = (time.time() - t0) * 1000
        ok_all &= ok
        print(f"{size:>6}  {'PASS' if ok else 'FAIL':<6} {dt:.0f} ms")

    spin(0.5)
    tail = [l for l in open("/tmp/loopback_uart.log").read().splitlines()
            if "TX " in l]
    if tail:
        print("\n" + tail[-1].split("]: ")[-1])

    node.destroy_node()
    rclpy.shutdown()
    codec.terminate(); codec.wait(timeout=5)
    uart.terminate(); uart.wait(timeout=5)
    print("\nRESULT:", "全部通过" if ok_all else "有失败")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
