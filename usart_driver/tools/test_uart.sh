#!/usr/bin/env bash
# uart_node + codec_node 端到端自测（socat 虚拟串口）
set -o pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true
python3 usart_driver/tools/test_uart.py
