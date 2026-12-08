# 业务层 -> 串口层：已经打包好的数据
uint8 id             # 包 ID
uint8[] payload      # 已编码的字节，长度由业务层决定
