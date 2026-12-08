# 串口运行状态，serial_node 默认 1 Hz 发布到 /serial_status
#
# 用于监控：收发频率、丢包率、队列深度、CRC 错误

# ---------------- 发送 ----------------
uint64 tx_frames        # 累计成功写入串口的帧数
uint32 tx_rate_hz       # 最近 1 秒实际发送帧率
uint64 tx_dropped       # 队列满时丢弃的帧数（drop_oldest 策略）
uint64 tx_rejected      # 队列满时拒绝的帧数（error 策略）
uint32 tx_queue_depth   # 当前发送队列长度
uint64 tx_would_block   # 写入遇到 EAGAIN 的次数（下游慢导致的退让重试）

# 丢包率 = (tx_dropped + tx_rejected) / (tx_dropped + tx_rejected + tx_frames)
float32 tx_drop_rate    # 0.0 ~ 1.0

# ---------------- 接收 ----------------
uint64 rx_frames        # 累计解析出的完整帧数
uint32 rx_rate_hz       # 最近 1 秒接收帧率
uint64 rx_crc_errors    # CRC 校验失败的帧数
uint64 rx_bytes         # 累计从串口读到的字节数
float32 rx_error_rate   # CRC 错误 / 总帧数，0.0 ~ 1.0
