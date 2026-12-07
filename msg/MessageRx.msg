# 串口接收帧描述（串口 -> ROS）
#
# 线上帧格式与 MessageTx 一致（没有 length 字节）：
#   [head1][head2][payload...][crc]
#
# 帧里不带长度，接收端这样定帧并校验：
#   - payload_length 参数 > 0：按这个定长切帧，CRC 覆盖 head1+head2+这 length 个字节
#   - payload_length = 0：沿用最近一次 /message_Tx 里的 length
#
# length 字段由解析结果填入，和发送侧保持同一套语义

uint8 head1        # 帧头第 1 字节
uint8 head2        # 帧头第 2 字节

uint8 length       # 数据长度（payload 字节数），由解析结果填入

uint8[] payload    # 数据本体
