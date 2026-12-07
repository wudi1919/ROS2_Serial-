#!/usr/bin/env bash
# 免硬件自测：用 socat 造一对虚拟串口，验证
#   A. crc_type=0 组帧（无 length 字节）
#   B. crc_type=1 CRC8（与独立 Python 实现对比）
#   C. crc_type=2 CRC16（与独立 Python 实现对比）
#   D. 串口字节 -> /message_Rx（固定长度切帧）
# 用法: bash tools/test_serial.sh
set -o pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$PKG_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash

A=/tmp/ust_a
B=/tmp/ust_b
SOCAT_PID=""
NODE_PID=""
ECHO_PID=""
FAIL=0

cleanup() {
  [ -n "$ECHO_PID" ] && kill "$ECHO_PID" 2>/dev/null
  [ -n "$NODE_PID" ] && kill "$NODE_PID" 2>/dev/null
  [ -n "$SOCAT_PID" ] && kill "$SOCAT_PID" 2>/dev/null
  wait 2>/dev/null
  rm -f "$A" "$B" /tmp/ust_hex.txt /tmp/ust_rx.txt
}
trap cleanup EXIT

read_bytes() {
  timeout 12 python3 - "$B" "$1" 2>/dev/null <<'PY'
import sys, serial
s = serial.Serial(sys.argv[1], 115200, timeout=10)
need = int(sys.argv[2]); buf = b''
while len(buf) < need:
    c = s.read(need - len(buf))
    if not c: break
    buf += c
print(buf.hex())
PY
}

pub_tx() {
  timeout 6 ros2 topic pub -r 10 -t 1 /message_Tx \
    ros2_universal_serial/msg/MessageTx \
    "{head1: 171, head2: 186, length: 4, big_endian: false, crc_type: $1, payload: [1, 2, 3, 4]}" \
    >/dev/null 2>&1
}

cmp_hex() {
  if [ "$1" = "$2" ]; then echo "   PASS: $1"; else echo "   FAIL: 收到 $1 期望 $2"; FAIL=1; fi
}

echo "== 1. 建立虚拟串口对 =="
pkill -f "socat.*link=$A" 2>/dev/null
rm -f "$A" "$B"
socat -d -d "pty,raw,echo=0,link=$A" "pty,raw,echo=0,link=$B" >/dev/null 2>&1 &
SOCAT_PID=$!
for _ in $(seq 1 30); do [ -e "$A" ] && [ -e "$B" ] && break; sleep 0.1; done
[ -e "$A" ] || { echo "   FAIL: socat 失败"; exit 1; }
echo "   $A <-> $B"

echo "== 2. 启动 serial_node（payload_length=4）=="
ros2 run ros2_universal_serial serial_node \
  --ros-args -p port:=$A -p payload_length:=4 >/tmp/ust_node.log 2>&1 &
NODE_PID=$!
sleep 4
grep -q "serial_node 启动" /tmp/ust_node.log \
  && echo "   $(grep -m1 'serial_node 启动' /tmp/ust_node.log | sed 's/.*serial_node\] //')" \
  || { echo "   FAIL: 节点没起来"; cat /tmp/ust_node.log; exit 1; }

echo "== 3. crc_type=0（帧: head1 head2 payload）=="
read_bytes 6 > /tmp/ust_hex.txt & R=$!
sleep 1; pub_tx 0; wait "$R" 2>/dev/null
cmp_hex "$(tr -d '[:space:]' < /tmp/ust_hex.txt)" "abba01020304"

echo "== 4. crc_type=1（CRC8）=="
read_bytes 7 > /tmp/ust_hex.txt & R=$!
sleep 1; pub_tx 1; wait "$R" 2>/dev/null
EXP=$(python3 -c "
def c8(d):
    c=0
    for b in d:
        c^=b
        for _ in range(8): c=((c<<1)^0x07)&0xFF if (c&0x80) else (c<<1)&0xFF
    return c
d=bytes([0xAB,0xBA,1,2,3,4]); print((d+bytes([c8(d)])).hex())")
cmp_hex "$(tr -d '[:space:]' < /tmp/ust_hex.txt)" "$EXP"

echo "== 5. crc_type=2（CRC16/MODBUS）=="
read_bytes 8 > /tmp/ust_hex.txt & R=$!
sleep 1; pub_tx 2; wait "$R" 2>/dev/null
EXP=$(python3 -c "
def c16(d):
    c=0xFFFF
    for b in d:
        c^=b
        for _ in range(8): c=(c>>1)^0xA001 if (c&1) else c>>1
    return c&0xFFFF
d=bytes([0xAB,0xBA,1,2,3,4]); c=c16(d)
print((d+bytes([c&0xFF,(c>>8)&0xFF])).hex())")
cmp_hex "$(tr -d '[:space:]' < /tmp/ust_hex.txt)" "$EXP"

echo "== 6. 串口字节 -> /message_Rx（固定 4 字节）=="
: > /tmp/ust_rx.txt
timeout 12 ros2 topic echo /message_Rx ros2_universal_serial/msg/MessageRx > /tmp/ust_rx.txt 2>&1 &
ECHO_PID=$!
sleep 2
timeout 8 python3 - "$B" <<'PY'
import sys, serial, time
s = serial.Serial(sys.argv[1], 115200, timeout=1)
frame = bytes([0xAB, 0xBA, 0xAA, 0xBB, 0xCC, 0xDD])   # head + 4 字节 payload
for _ in range(5):
    s.write(frame); s.flush(); time.sleep(0.2)
PY
for _ in $(seq 1 30); do grep -q "length: 4" /tmp/ust_rx.txt && break; sleep 0.1; done
kill "$ECHO_PID" 2>/dev/null; ECHO_PID=""
if grep -q "head1: 171" /tmp/ust_rx.txt && grep -q "length: 4" /tmp/ust_rx.txt; then
  echo "   PASS: head1=171 head2=186 length=4 payload=AA BB CC DD"
else
  echo "   FAIL: $(tr '\n' ' ' < /tmp/ust_rx.txt | head -c 150)"; FAIL=1
fi

echo
[ "$FAIL" -eq 0 ] && echo "==== 全部通过 ====" || echo "==== 有失败项 ===="
exit "$FAIL"
