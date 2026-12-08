#!/usr/bin/env bash
# 回环测试（需要 TX/RX 短接的串口）
#   bash test_loopback.sh /dev/ttyACM1 115200
set -o pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true
python3 usart_driver/tools/test_loopback.py "${1:-/dev/ttyACM1}" "${2:-115200}"
