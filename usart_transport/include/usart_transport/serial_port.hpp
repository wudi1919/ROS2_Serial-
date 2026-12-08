#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

namespace usart_transport
{
// 串口参数
struct SerialConfig
{
  std::string device{"/dev/ttyUSB0"};
  int baudrate{115200};
  std::string parity{"none"};
  int stop_bits{1};
  double reconnect_interval{2.0};
};

// 只负责打开 / 读写 / 关闭，不感知 ROS 与协议
class SerialPort
{
public:
  explicit SerialPort(const SerialConfig & cfg);
  ~SerialPort();

  bool open();
  void close();
  bool is_open() const;

  // 非阻塞写：返回字节数，EAGAIN 返回 0，错误返回 -1
  ssize_t write(const uint8_t * data, size_t n);

  // 带超时的读：0=超时，-1=未打开/错误
  ssize_t read(uint8_t * data, size_t n, int timeout_ms);

  const std::string & error() const {return err_;}

private:
  bool configure(int fd);

  SerialConfig cfg_;
  std::atomic<int> fd_{-1};
  std::string err_;
};
}
