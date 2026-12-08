# 串口层发送请求：业务层组装好后丢给 serial_node
# payload 长度由业务层决定（变长），帧里的长度字节由 serial_node 自动写入

uint8 head1          # 帧头第 1 字节
uint8 head2          # 帧头第 2 字节
uint8[] payload      # 数据本体，长度不限（受 kMaxPayload 限制）

uint8 crc_type       # 0 无 / 1 CRC8-ATM / 2 CRC16-MODBUS / 3 CRC8-Dallas
uint8 crc_range      # 0 整帧 / 1 仅 payload
bool big_endian      # 仅供业务层参考，串口层不改字节
