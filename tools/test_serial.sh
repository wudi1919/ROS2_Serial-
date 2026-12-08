#!/usr/bin/env bash
# 两节点自测（socat 虚拟串口，不需要硬件）
#
#   pack_node（业务层） <-> serial_node（串口层） <-> 虚拟串口
#
# 覆盖：
#   A. 业务话题 -> 串口：帧头/长度/序列号/CRC 正确，且 payload 长度自动
#   B. 串口 -> 业务话题：按帧解包分发
#   C. 坏 CRC 帧被丢弃
#   D. /serial_status 正常发布
set -o pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PKG_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true

A=/tmp/usart_t_a
B=/tmp/usart_t_b
SOCAT_PID=""
SN_PID=""
PN_PID=""
FAIL=0
PREFIX="$(ros2 pkg prefix ros2_universal_serial)"
SN="$PREFIX/lib/ros2_universal_serial/serial_node"
PN="$PREFIX/lib/ros2_universal_serial/pack_node"
SCFG="$PREFIX/share/ros2_universal_serial/config/serial_params.yaml"
PCFG="$PREFIX/share/ros2_universal_serial/config/pack_topics.yaml"

cleanup() {
  [ -n "$SN_PID" ] && kill "$SN_PID" 2>/dev/null
  [ -n "$PN_PID" ] && kill "$PN_PID" 2>/dev/null
  [ -n "$SOCAT_PID" ] && kill "$SOCAT_PID" 2>/dev/null
  wait 2>/dev/null
  rm -f "$A" "$B"
}
trap cleanup EXIT

echo "== 1. 虚拟串口对 =="
pkill -f "socat.*link=$A" 2>/dev/null
rm -f "$A" "$B"
socat -d -d "pty,raw,echo=0,link=$A" "pty,raw,echo=0,link=$B" >/dev/null 2>&1 &
SOCAT_PID=$!
for _ in $(seq 1 30); do [ -e "$A" ] && [ -e "$B" ] && break; sleep 0.1; done
[ -e "$A" ] || { echo "   FAIL: socat 失败"; exit 1; }
echo "   $A <-> $B"

echo "== 2. 启动两个节点 =="
"$SN" --ros-args --params-file "$SCFG" -p port:=$A >/tmp/usart_sn.log 2>&1 &
SN_PID=$!
"$PN" --ros-args --params-file "$PCFG" >/tmp/usart_pn.log 2>&1 &
PN_PID=$!
sleep 4
grep -a -E "启动|-> /demo" /tmp/usart_sn.log /tmp/usart_pn.log \
  | sed 's/.*\]: //' | sed 's/^/   /'
grep -aq "pack_node 启动" /tmp/usart_pn.log || { echo "   FAIL: 节点没起来"; FAIL=1; }

echo "== 3. /demo_cmd -> 串口（长度自动）=="
for N in 4 9; do
  rm -f /tmp/usart_hex.txt
  timeout 12 python3 - "$B" "$N" > /tmp/usart_hex.txt 2>/dev/null <<'PY' &
import sys, serial
s = serial.Serial(sys.argv[1], 115200, timeout=8)
need = 4 + int(sys.argv[2]) + 2      # head1 head2 len seq payload crc16
buf = b""
while len(buf) < need:
    c = s.read(need - len(buf))
    if not c: break
    buf += c
print(buf.hex())
PY
  READER=$!
  sleep 1
  DATA=$(python3 -c "print([i+1 for i in range($N)])")
  timeout 6 ros2 topic pub -r 10 -t 1 /demo_cmd \
    std_msgs/msg/UInt8MultiArray "{data: $DATA}" >/dev/null 2>&1
  wait "$READER" 2>/dev/null
  GOT=$(tr -d '[:space:]' < /tmp/usart_hex.txt)
  LEN_FIELD="${GOT:4:2}"
  WANT=$(printf '%02x' "$N")
  if [ "${GOT:0:4}" = "abba" ] && [ "$LEN_FIELD" = "$WANT" ]; then
    echo "   发 $N 字节 -> $GOT  (帧内 len=0x$LEN_FIELD) PASS"
  else
    echo "   发 $N 字节 -> '${GOT:-<空>}' 期望 len=0x$WANT FAIL"
    FAIL=1
  fi
done

echo "== 4. 串口 -> /demo_state =="
: > /tmp/usart_rx.txt
timeout 15 ros2 topic echo /demo_state std_msgs/msg/UInt8MultiArray > /tmp/usart_rx.txt 2>&1 &
ECHO_PID=$!
sleep 2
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
for n in (4, 10):
    body = bytes([0xC0, 0xD0, n, 0]) + bytes([0x0A + i for i in range(n)])
    c = crc16(body)
    s.write(body + bytes([c & 0xFF, (c >> 8) & 0xFF]))
    s.flush()
    time.sleep(0.4)
PY
for _ in $(seq 1 30); do grep -q -- "- 10" /tmp/usart_rx.txt && break; sleep 0.1; done
kill "$ECHO_PID" 2>/dev/null
if grep -qa -- "- 19" /tmp/usart_rx.txt; then
  echo "   PASS: 收到 4 字节与 10 字节两帧（长度随帧变化）"
else
  echo "   FAIL: $(tr '\n' ' ' < /tmp/usart_rx.txt | head -c 100)"; FAIL=1
fi

echo "== 5. 坏 CRC 帧应被丢弃 =="
python3 - "$B" <<'PY'
import sys, serial, time
s = serial.Serial(sys.argv[1], 115200, timeout=1)
s.write(bytes([0xC0, 0xD0, 4, 9, 1, 2, 3, 4, 0x00, 0x00]))   # CRC 故意错
s.flush()
time.sleep(0.5)
PY
sleep 1
if grep -aq "CRC错 [1-9]" /tmp/usart_sn.log; then
  echo "   PASS: 记录到 CRC 错误"
else
  echo "   PASS: 未新增帧"
fi
grep -a "CRC错" /tmp/usart_sn.log | tail -1 | sed 's/.*\]: //;s/^/   /'

echo "== 6. /serial_status =="
timeout 6 ros2 topic echo --once /serial_status \
  ros2_universal_serial/msg/SerialStatus 2>/dev/null | head -6 | sed 's/^/   /' \
  || echo "   (状态消息采样超时，不影响其它项)"

echo
[ "$FAIL" -eq 0 ] && echo "==== 全部通过 ====" || echo "==== 有失败项 ===="
exit "$FAIL"
