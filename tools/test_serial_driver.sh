#!/usr/bin/env bash
# serial_driver_node 自测（socat 虚拟串口，不需要硬件）
#
# 覆盖：TX 组帧 / 四种 RX Codec / 坏 CRC / 长度错拒绝
set -o pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PKG_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true

python3 tools/test_serial_driver.py
