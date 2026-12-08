#!/usr/bin/env python3
"""分层架构 serial_driver_node 测试 + 旧功能回归检查"""
import os
import struct
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node as RNode
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState

A, B = "/tmp/sd_a", "/tmp/sd_b"
P = os.path.expanduser(
    "~/Desktop/ROS2_Code/ros2_universal_serial/install/ros2_universal_serial")
BIN = f"{P}/lib/ros2_universal_serial/serial_driver_node"


def crc8_atm(d):
    c = 0
    for b in d:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def frame(pid, seq, payload, sof=0xAA, ver=0x01):
    body = bytes([sof, ver, pid, seq, len(payload)]) + payload
    return body + bytes([crc8_atm(body)])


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

    cfg = open(f"{P}/share/ros2_universal_serial/config/serial_driver.yaml").read()
    open("/tmp/sd.yaml", "w").write(cfg.replace("/dev/ttyUSB0", A))

    node = subprocess.Popen(
        [BIN, "--ros-args", "-p", "config_file:=/tmp/sd.yaml"],
        stdout=open("/tmp/sd.log", "w"), stderr=subprocess.STDOUT)
    time.sleep(4)

    print("=== 启动 ===")
    for l in open("/tmp/sd.log").read().splitlines():
        if "启动" in l or "ID=" in l or "已打开" in l or "失败" in l:
            print("  " + l.split("]: ")[-1])
    print()

    rclpy.init()
    probe = RNode("sd_probe")
    vel_pub = probe.create_publisher(Twist, "/cmd_vel", 10)
    odom_got, imu_got, joint_got = [], [], []
    probe.create_subscription(Odometry, "/odom", lambda m: odom_got.append(m), 10)
    probe.create_subscription(Imu, "/imu/data", lambda m: imu_got.append(m), 10)
    probe.create_subscription(JointState, "/joint_states",
                              lambda m: joint_got.append(m), 10)
    time.sleep(2)

    import serial
    ser = serial.Serial(B, 115200, timeout=0.01)
    ok = True

    def check(name, cond, extra=""):
        nonlocal ok
        ok &= cond
        print(f"  {name}: {'PASS' if cond else 'FAIL'} {extra}")

    # 1. TX: Twist -> 帧
    print("=" * 64)
    print("1. /cmd_vel -> 帧（CmdVelCodec）")
    print("=" * 64)
    ser.reset_input_buffer()
    m = Twist()
    m.linear.x, m.linear.y, m.angular.z = 0.5, 0.1, 1.2
    vel_pub.publish(m)
    time.sleep(0.6)
    raw = bytes(ser.read(4096))
    exp_payload = struct.pack("<fff", 0.5, 0.1, 1.2)
    print(f"  帧: {raw.hex(' ').upper()}")
    check("帧结构", len(raw) >= 18 and raw[0] == 0xAA and raw[1] == 0x01 and
          raw[2] == 0x41 and raw[4] == 12 and raw[5:17] == exp_payload and
          raw[17] == crc8_atm(raw[:17]))

    # 2. RX: odom
    print()
    print("=" * 64)
    print("2. 帧 -> /odom（OdomCodec）")
    print("=" * 64)
    payload = struct.pack("<fffff", 1.5, 2.5, 0.7, 0.3, 0.4)
    ser.write(frame(0x42, 0, payload)); ser.flush()
    t0 = time.time()
    while time.time() - t0 < 1.5 and not odom_got:
        rclpy.spin_once(probe, timeout_sec=0.05)
    if odom_got:
        o = odom_got[0]
        check("odom", abs(o.pose.pose.position.x - 1.5) < 1e-4 and
              abs(o.twist.twist.angular.z - 0.4) < 1e-4,
              f"x={o.pose.pose.position.x:.2f} wz={o.twist.twist.angular.z:.2f}")
    else:
        check("odom", False, "未收到")

    # 3. RX: imu
    print()
    print("=" * 64)
    print("3. 帧 -> /imu/data（ImuCodec）")
    print("=" * 64)
    payload = struct.pack("<ffffff", 1.0, 2.0, 9.8, 0.1, 0.2, 0.3)
    ser.write(frame(0x43, 0, payload)); ser.flush()
    t0 = time.time()
    while time.time() - t0 < 1.5 and not imu_got:
        rclpy.spin_once(probe, timeout_sec=0.05)
    if imu_got:
        i = imu_got[0]
        check("imu", abs(i.linear_acceleration.z - 9.8) < 1e-3 and
              abs(i.angular_velocity.z - 0.3) < 1e-4,
              f"az={i.linear_acceleration.z:.2f} gz={i.angular_velocity.z:.2f}")
    else:
        check("imu", False, "未收到")

    # 4. RX: joint_state
    print()
    print("=" * 64)
    print("4. 帧 -> /joint_states（JointStateCodec）")
    print("=" * 64)
    payload = struct.pack("<ffffff", 0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
    ser.write(frame(0x44, 0, payload)); ser.flush()
    t0 = time.time()
    while time.time() - t0 < 1.5 and not joint_got:
        rclpy.spin_once(probe, timeout_sec=0.05)
    if joint_got:
        j = joint_got[0]
        check("joint_state", len(j.position) == 6 and abs(j.position[5] - 0.6) < 1e-4,
              f"n={len(j.position)} p5={j.position[5]:.2f}")
    else:
        check("joint_state", False, "未收到")

    # 5. 坏 CRC
    print()
    print("=" * 64)
    print("5. 坏 CRC 帧")
    print("=" * 64)
    odom_got.clear()
    bad = bytearray(frame(0x42, 1, struct.pack("<fffff", 9, 9, 9, 9, 9)))
    bad[-1] ^= 0xFF
    ser.write(bytes(bad)); ser.flush()
    t0 = time.time()
    while time.time() - t0 < 1.0:
        rclpy.spin_once(probe, timeout_sec=0.05)
    check("坏 CRC 丢弃", not odom_got)

    # 6. 变长 payload（同 ID 不同长度）
    print()
    print("=" * 64)
    print("6. 同 ID 不同长度（变长支持）")
    print("=" * 64)
    for n in (20, 20):
        odom_got.clear()
        payload = struct.pack("<fffff", 0.1 * n, 0.0, 0.0, 0.0, 0.0)
        ser.write(frame(0x42, 2, payload)); ser.flush()
        t0 = time.time()
        while time.time() - t0 < 1.0 and not odom_got:
            rclpy.spin_once(probe, timeout_sec=0.05)
    check("标准长度", bool(odom_got))
    odom_got.clear()
    ser.write(frame(0x42, 3, b"\x00" * 8)); ser.flush()   # 长度不对，Codec 拒绝
    t0 = time.time()
    while time.time() - t0 < 1.0:
        rclpy.spin_once(probe, timeout_sec=0.05)
    check("长度错由 Codec 拒绝", not odom_got)

    probe.destroy_node()
    rclpy.shutdown()
    ser.close()
    node.terminate(); node.wait(timeout=5)
    socat.terminate(); socat.wait(timeout=3)

    print()
    print("RESULT:", "全部通过" if ok else "有失败")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
