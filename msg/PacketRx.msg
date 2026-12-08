# 串口层 -> 业务层：拆出来的一帧
uint8 id             # 包 ID
uint8 seq            # 序列号
uint8[] payload      # 原始字节，长度由帧里的 LEN 决定
