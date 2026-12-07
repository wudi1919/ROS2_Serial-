# 串口发送帧描述（ROS -> 串口）
#
# 线上帧格式（没有 length 字节）：
#   [head1][head2][payload...][crc]
#   帧头之后直接就是数据，crc 长度由 crc_type 决定
#
# length 是权威字段（在话题里，不在帧里）：
#   - 帧里只写 length 个数据字节，payload 多出的部分被忽略
#   - CRC 也只覆盖这 length 个字节
#   - length 本身不写进串口帧
#   - payload 少于 length 时报错并丢弃本帧

uint8 head1        # 帧头第 1 字节，例如 0xAB = 171
uint8 head2        # 帧头第 2 字节，例如 0xBA = 186

uint8 length       # 数据长度（payload 字节数），两个 int16 就是 4
                   # 权威字段：决定帧里写几个字节、CRC 算几个字节；本身不入帧

bool big_endian    # true = 大端，false = 小端（payload 内多字节字段的字节序）

uint8 crc_type     # 校验类型：0=不校验  1=CRC8  2=CRC16

uint8[] payload    # 数据本体
