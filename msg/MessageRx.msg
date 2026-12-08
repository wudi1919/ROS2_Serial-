# 串口层接收结果：解析出一帧后发出来

uint8 head1          # 帧头第 1 字节
uint8 head2          # 帧头第 2 字节
uint8 seq            # 序列号（帧里没带时为 0）
uint8[] payload      # 数据本体，长度由帧决定
