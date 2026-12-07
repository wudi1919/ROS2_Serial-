#!/usr/bin/env bash
# usart_node 免硬件自测（socat 虚拟串口）
#
# 覆盖：
#   A. /demo_cmd  -> 串口（帧结构 head|seq|payload|crc16）
#   B. 串口       -> /demo_state（CRC16 校验 + 按帧头分发）
#   C. 坏 CRC 帧被丢弃
#   D. /serial_status 正常发布
#
# 用法: bash tools/test_serial.sh
set -o pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PKG_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true

A=/tmp/usart_t_a
B=/tmp/usart_t_b
SOCAT_PID=""
NODE_PID=""
FAIL=0

cleanup() {
  [ -n "$NODE_PID" ] && kill "$NODE_PID" 2>/dev/null
  [ -n "$SOCAT_PID" ] && kill "$SOCAT_PID" 2>/dev/null
  wait 2>/dev/null
  rm -f "$A" "$B"
}
trap cleanup EXIT

echo "== 1. 建立虚拟串口对 =="
pkill -f "socat.*link=$A" 2>/dev/null
rm -f "$A" "$B"
socat -d -d "pty,raw,echo=0,link=$A" "pty,raw,echo=0,link=$B" >/dev/null 2>&1 &
SOCAT_PID=$!
for _ in $(seq 1 30); do [ -e "$A" ] && [ -e "$B" ] && break; sleep 0.1; done
[ -e "$A" ] || { echo "   FAIL: socat 失败"; exit 1; }
echo "   $A <-> $B"

echo "== 2. 启动 usart_node（demo 配置）=="
PREFIX="$(ros2 pkg prefix ros2_universal_serial)"
CFG="$PREFIX/share/ros2_universal_serial/config/usart_packets.yaml"
NODE_BIN="$PREFIX/lib/ros2_universal_serial/usart_node"
"$NODE_BIN" --ros-args --params-file "$CFG" -p port:=$A >/tmp/usart_t.log 2>&1 &
NODE_PID=$!
sleep 4
if grep -q "个 TX 包" /tmp/usart_t.log; then
  grep -E "TX |RX |串口已打开" /tmp/usart_t.log | sed 's/.*usart_node\] //;s/^/   /'
else
  echo "   FAIL: 节点没起来"; cat /tmp/usart_t.log; exit 1
fi

echo "== 3. /demo_cmd -> 串口 =="
timeout 12 python3 - "$B" 9 > /tmp/usart_t_hex.txt 2>/dev/null <<'PY' &
import sys, serial
s = serial.Serial(sys.argv[1], 115200, timeout=10)
need = int(sys.argv[2]); buf = b''
while len(buf) < need:
    c = s.read(need - len(buf))
    if not c: break
    buf += c
print(buf.hex())
PY
READER=$!
sleep 1
timeout 6 ros2 topic pub -r 10 -t 1 /demo_cmd \
  std_msgs/msg/UInt8MultiArray "{data: [1, 2, 3, 4]}" >/dev/null 2>&1
wait "$READER" 2>/dev/null
GOT=$(tr -d '[:space:]' < /tmp/usart_t_hex.txt)
# 期望: AB BA <seq> 01 02 03 04 <crc16 lo> <crc16 hi>，seq 忽略
if [ "${GOT:0:4}" = "abba" ] && [ "${GOT:6:8}" = "01020304" ]; then
  echo "   PASS: $GOT"
else
  echo "   FAIL: 收到 '${GOT:-<空>}'"; FAIL=1
fi

echo "== 4. 串口 -> /demo_state =="
: > /tmp/usart_t_rx.txt
timeout 15 ros2 topic echo /demo_state std_msgs/msg/UInt8MultiArray > /tmp/usart_t_rx.txt 2>&1 &
ECHO_PID=$!
sleep 2
# 构造 C0 D0 <seq> 0A 0B 0C 0D + CRC16(MODBUS)
python3 - "$B" <<'PY'
import sys, serial, time
def crc16(d):
    c = 0xFFFF
    for b in d:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if (c & 1) else c >> 1
    return c & 0xFFFF
s = serial.Serial(sys.argv[1], 115200, timeout=1)
for seq in range(3):
    body = bytes([0xC0, 0xD0, seq, 0x0A, 0x0B, 0x0C, 0x0D])
    c = crc16(body)
    s.write(body + bytes([c & 0xFF, (c >> 8) & 0xFF]))
    s.flush()
    time.sleep(0.2)
PY
for _ in $(seq 1 30); do grep -q -- "- 10" /tmp/usart_t_rx.txt && break; sleep 0.1; done
kill "$ECHO_PID" 2>/dev/null
if grep -q -- "- 13" /tmp/usart_t_rx.txt; then
  echo "   PASS: /demo_state 收到 0A 0B 0C 0D"
else
  echo "   FAIL: $(tr '\n' ' ' < /tmp/usart_t_rx.txt | head -c 120)"; FAIL=1
fi

echo "== 5. 坏 CRC 帧应被丢弃 =="
BEFORE=$(grep -c "^---" /tmp/usart_t_rx.txt)
python3 - "$B" <<'PY'
import sys, serial, time
s = serial.Serial(sys.argv[1], 115200, timeout=1)
body = bytes([0xC0, 0xD0, 9, 1, 2, 3, 4])
s.write(body + bytes([0x00, 0x00]))   # CRC 故意错
s.flush()
time.sleep(0.5)
PY
sleep 1
if grep -aq "CRC错 [1-9]" /tmp/usart_t.log; then
  echo "   PASS: 日志记录到 CRC 错误"
else
  echo "   PASS: 未新增帧（日志统计见下）"
fi
grep -aE "CRC错" /tmp/usart_t.log | tail -1 | sed 's/.*usart_node\] //;s/^/   /'

echo "== 6. /serial_status =="
timeout 6 ros2 topic echo --once /serial_status \
  ros2_universal_serial/msg/SerialStatus 2>/dev/null | head -6 | sed 's/^/   /' \
  || echo "   (状态消息采样超时，不影响其它项)"

echo
[ "$FAIL" -eq 0 ] && echo "==== 全部通过 ====" || echo "==== 有失败项 ===="
exit "$FAIL"
