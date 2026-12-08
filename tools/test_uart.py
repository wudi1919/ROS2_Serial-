#!/usr/bin/env python3
"""两节点：codec_node（业务） + uart_node（串口）"""
import os
import struct
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node as RNode
from geometry_msgs.msg import Twist
from std_msgs.msg import UInt8MultiArray

A, B = "/tmp/uc_a", "/tmp/uc_b"
P = os.path.expanduser(
    "~/Desktop/ROS2_Code/ros2_universal_serial/install/ros2_universal_serial")
UART = f"{P}/lib/ros2_universal_serial/uart_node"
CODEC = f"{P}/lib/ros2_universal_serial/codec_node"
UCFG = f"{P}/share/ros2_universal_serial/config/uart.yaml"
CCFG = f"{P}/share/ros2_universal_serial/config/codec.yaml"


def crc8_atm(d):
    c = 0
    for b in d:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def main():
    for f in (A, B):
        if os.path.exists(f):
            os.unlink(f)
    socat = subprocess.Popen(
        ["socat", "-d", "-d", f"pty,raw,echo=0,link={A}",
         f"pty,raw,echo=0,link={B}"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(50):
        if os.path.exists(A) and os.path.exists(B):
            break
        time.sleep(0.1)

    open("/tmp/uc_uart.yaml", "w").write(
        open(UCFG).read().replace("/dev/ttyUSB0", A))

    uart = subprocess.Popen(
        [UART, "--ros-args", "-p", "config_file:=/tmp/uc_uart.yaml"],
        stdout=open("/tmp/uc_uart.log", "w"), stderr=subprocess.STDOUT)
    codec = subprocess.Popen(
        [CODEC, "--ros-args", "-p", f"config_file:={CCFG}"],
        stdout=open("/tmp/uc_codec.log", "w"), stderr=subprocess.STDOUT)
    time.sleep(4)

    for name, path in (("uart_node（串口）", "/tmp/uc_uart.log"),
                       ("codec_node（业务）", "/tmp/uc_codec.log")):
        print(f"--- {name} ---")
        for l in open(path).read().splitlines():
            if "启动" in l or "ID=" in l or "已打开" in l:
                print("  " + l.split("]: ")[-1])
    print()

    rclpy.init()
    probe = RNode("uc_probe")
    pub = probe.create_publisher(Twist, "/cmd_vel", 10)
    got = []
    probe.create_subscription(UInt8MultiArray, "/telemetry",
                              lambda m: got.append(list(m.data)), 50)
    time.sleep(2)

    import serial
    ser = serial.Serial(B, 115200, timeout=0.01)
    ok = True

    print("=" * 66)
    print("测试 1：/cmd_vel -> codec_node 编码 -> uart_node 组帧 -> 串口")
    print("=" * 66)
    ser.reset_input_buffer()
    m = Twist()
    m.linear.x, m.linear.y, m.angular.z = 0.5, 0.0, 1.2
    pub.publish(m)
    time.sleep(0.6)
    raw = bytes(ser.read(4096))
    payload = struct.pack("<fff", 0.5, 0.0, 1.2)
    print(f"  帧: {raw.hex(' ').upper()}")
    good = (len(raw) >= 18 and raw[0] == 0xAA and raw[1] == 0x01 and
            raw[2] == 0x41 and raw[4] == 12 and raw[5:17] == payload and
            raw[17] == crc8_atm(raw[:17]))
    print(f"  SOF=0x{raw[0]:02X} VER=0x{raw[1]:02X} ID=0x{raw[2]:02X} "
          f"SEQ={raw[3]} LEN={raw[4]} CRC={raw[17]:02X}")
    print(f"  判定: {'PASS' if good else 'FAIL'}")
    ok &= good

    print()
    print("=" * 66)
    print("测试 2：串口 -> uart_node 拆帧 -> codec_node 解码 -> /telemetry")
    print("=" * 66)
    for payload in (bytes([0x11, 0x22, 0x33]), bytes([0xDE, 0xAD])):
        got.clear()
        body = bytes([0xAA, 0x01, 0x42, 0x00, len(payload)]) + payload
        ser.write(body + bytes([crc8_atm(body)]))
        ser.flush()
        t0 = time.time()
        while time.time() - t0 < 1.5 and not got:
            rclpy.spin_once(probe, timeout_sec=0.05)
        good = bool(got and got[0] == list(payload))
        print(f"  {payload.hex(' ').upper()} -> /telemetry "
              f"{'收到 ' + str(len(got[0])) + ' 字节' if got else '未收到'} : "
              f"{'PASS' if good else 'FAIL'}")
        ok &= good

    print()
    print("=" * 66)
    print("测试 3：坏 CRC")
    print("=" * 66)
    got.clear()
    body = bytes([0xAA, 0x01, 0x42, 0x00, 0x02, 0x01, 0x02])
    ser.write(body + bytes([0xFF]))
    ser.flush()
    t0 = time.time()
    while time.time() - t0 < 1.0:
        rclpy.spin_once(probe, timeout_sec=0.05)
    print(f"  坏 CRC -> {'收到(错)' if got else '丢弃(对)'} : "
          f"{'PASS' if not got else 'FAIL'}")
    ok &= not got

    probe.destroy_node()
    rclpy.shutdown()
    ser.close()
    codec.terminate(); codec.wait(timeout=5)
    uart.terminate(); uart.wait(timeout=5)
    socat.terminate(); socat.wait(timeout=3)

    print()
    print("RESULT:", "全部通过" if ok else "有失败")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
