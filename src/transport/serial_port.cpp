#include "ros2_universal_serial/transport/serial_port.hpp"

#include <cerrno>
#include <cstring>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace serial_driver
{

SerialPort::SerialPort(const SerialConfig & cfg)
: cfg_(cfg) {}

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open()
{
  if (is_open()) {return true;}
  const int fd = ::open(cfg_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    err_ = std::strerror(errno);
    return false;
  }
  if (!configure(fd)) {
    ::close(fd);
    return false;
  }
  fd_.store(fd);
  err_.clear();
  return true;
}

void SerialPort::close()
{
  const int fd = fd_.exchange(-1);
  if (fd >= 0) {::close(fd);}
}

bool SerialPort::is_open() const
{
  return fd_.load() >= 0;
}

ssize_t SerialPort::write(const uint8_t * data, size_t n)
{
  const int fd = fd_.load();
  if (fd < 0) {return -1;}
  const ssize_t w = ::write(fd, data, n);
  if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {return 0;}
  return w;
}

ssize_t SerialPort::read(uint8_t * data, size_t n, int timeout_ms)
{
  const int fd = fd_.load();
  if (fd < 0) {return -1;}

  struct pollfd pfd;
  pfd.fd = fd;
  pfd.events = POLLIN;
  const int pr = ::poll(&pfd, 1, timeout_ms);
  if (pr <= 0) {return 0;}

  const ssize_t r = ::read(fd, data, n);
  if (r < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {return 0;}
    return -1;
  }
  return r;
}

bool SerialPort::configure(int fd)
{
  struct termios tio {};
  if (tcgetattr(fd, &tio) != 0) {
    err_ = std::strerror(errno);
    return false;
  }
  cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~CSIZE;
  tio.c_cflag |= CS8;
  tio.c_cflag &= ~(PARENB | PARODD);
  if (cfg_.parity == "odd") {
    tio.c_cflag |= (PARENB | PARODD);
  } else if (cfg_.parity == "even") {
    tio.c_cflag |= PARENB;
  }
  if (cfg_.stop_bits == 2) {tio.c_cflag |= CSTOPB;} else {tio.c_cflag &= ~CSTOPB;}
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;

  speed_t sp = B115200;
  switch (cfg_.baudrate) {
    case 9600: sp = B9600; break;
    case 19200: sp = B19200; break;
    case 38400: sp = B38400; break;
    case 57600: sp = B57600; break;
    case 115200: sp = B115200; break;
    case 230400: sp = B230400; break;
    case 460800: sp = B460800; break;
    case 921600: sp = B921600; break;
    default: sp = B115200; break;
  }
  cfsetispeed(&tio, sp);
  cfsetospeed(&tio, sp);

  if (tcsetattr(fd, TCSANOW, &tio) != 0) {
    err_ = std::strerror(errno);
    return false;
  }
  return true;
}

}
