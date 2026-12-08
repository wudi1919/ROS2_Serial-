#!/usr/bin/env bash
# uart_node + codec_node 自测（socat 虚拟串口，不需要硬件）
set -o pipefail
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PKG_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true
python3 tools/test_uart.py
