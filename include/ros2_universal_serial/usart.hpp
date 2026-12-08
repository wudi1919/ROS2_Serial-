// =============================================================================
// usart.hpp  ——  统一串口帧 + 包编解码工具（不依赖 ROS）
//
// 设计：每个「包」自带一套帧头，帧头即包类型标识；长度不在帧里，
//       由收发双方按「帧头 -> 长度」映射得知（配置驱动）。
//
//   ┌───────┬───────┬──────┬───────────────┬───────────────┐
//   │ head1 │ head2 │  seq │    payload    │      crc      │
//   │  1B   │  1B   │  1B  │   length 字节  │ 0/1/2 字节    │
//   └───────┴───────┴──────┴───────────────┴───────────────┘
//
//   - head1/head2 : 包类型标识，每个包可以不同（不同设备/不同指令共存）
//   - seq         : 序列号 0~255 循环，接收端据此检测丢包
//   - length      : 由配置给出，不占帧字节
//   - crc         : crc_type 决定（CRC 覆盖 head1 + head2 + seq + payload）
//                     0 = 不校验
//                     1 = CRC8  / ATM          poly 0x07  init 0x00  不反转
//                     2 = CRC16 / MODBUS       poly 0xA001(反射) init 0xFFFF 低字节在前
//                     3 = CRC8  / Dallas-Maxim poly 0x31(反射 0x8C) init 0x00
//
//   总帧长 = 2(头) + 1(seq) + length + 2(crc)
// =============================================================================

#ifndef ROS2_UNIVERSAL_SERIAL__USART_HPP_
#define ROS2_UNIVERSAL_SERIAL__USART_HPP_

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <type_traits>
#include <utility>
#include <vector>

namespace usart
{

constexpr size_t kMaxPayload = 250;
constexpr size_t kHeaderLen = 3;                      // head1 head2 seq
constexpr size_t kCrcLen = 2;
constexpr size_t kFrameOverhead = kHeaderLen + kCrcLen;

using Header = std::pair<uint8_t, uint8_t>;

// 一个包的静态描述：payload 长度 + 校验类型
struct PacketSpec
{
  uint8_t length{0};
  uint8_t crc_type{2};      // 0 无 / 1 CRC8 / 2 CRC16
};

// ---------------------------------------------------------------------------
// CRC-16/MODBUS：poly 0xA001(反射)，init 0xFFFF
// ---------------------------------------------------------------------------
// CRC-8/ATM：poly 0x07, init 0x00
inline uint8_t crc8(const uint8_t * data, size_t n)
{
  uint8_t crc = 0x00;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                         : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

// CRC-8/Dallas-Maxim：poly 0x31（反射形式 0x8C），init 0x00
inline uint8_t crc8_dallas(const uint8_t * data, size_t n)
{
  uint8_t crc = 0x00;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 1) ? static_cast<uint8_t>((crc >> 1) ^ 0x8C)
                      : static_cast<uint8_t>(crc >> 1);
    }
  }
  return crc;
}

inline size_t crc_len_of(uint8_t crc_type)
{
  return (crc_type == 1 || crc_type == 3) ? 1 : (crc_type == 2 ? 2 : 0);
}

inline uint16_t crc16(const uint8_t * data, size_t n)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001)
                      : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

// ---------------------------------------------------------------------------
// 帧
// ---------------------------------------------------------------------------
struct Frame
{
  uint8_t head1{0};
  uint8_t head2{0};
  uint8_t seq{0};
  uint8_t crc_type{2};
  std::vector<uint8_t> payload;
};

inline Header header_of(const Frame & f) {return {f.head1, f.head2};}

/// 组帧：head1 head2 seq payload crc16
inline std::vector<uint8_t> encode_frame(
  uint8_t head1, uint8_t head2, uint8_t seq,
  const std::vector<uint8_t> & payload, uint8_t crc_type)
{
  std::vector<uint8_t> f;
  f.reserve(payload.size() + kFrameOverhead);
  f.push_back(head1);
  f.push_back(head2);
  f.push_back(seq);
  f.insert(f.end(), payload.begin(), payload.end());

  if (crc_type == 1) {
    f.push_back(crc8(f.data(), f.size()));
  } else if (crc_type == 3) {
    f.push_back(crc8_dallas(f.data(), f.size()));
  } else if (crc_type == 2) {
    const uint16_t c = crc16(f.data(), f.size());
    f.push_back(static_cast<uint8_t>(c & 0xFF));
    f.push_back(static_cast<uint8_t>((c >> 8) & 0xFF));
  }
  return f;
}

// ---------------------------------------------------------------------------
// 拆帧器
//
// 必须先 set_packets()，告诉它「哪些帧头、各自 payload 多少字节」，
// 否则没有长度字节就无法定帧。
// ---------------------------------------------------------------------------
class Parser
{
public:
  struct Result
  {
    std::vector<Frame> frames;
    size_t crc_errors{0};
    size_t seq_gaps{0};        // 同一帧头的序列号跳变次数
    size_t unknown_head{0};    // 未注册帧头导致的滑动字节数
  };

  void set_packets(const std::map<Header, PacketSpec> & specs)
  {
    specs_ = specs;
    buf_.clear();
    last_seq_.clear();
    has_seq_.clear();
  }

  bool empty() const {return specs_.empty();}

  Result feed(const uint8_t * data, size_t n)
  {
    Result r;
    if (specs_.empty()) {return r;}     // 没配置包表，什么也解析不了

    buf_.insert(buf_.end(), data, data + n);
    size_t i = 0;

    while (i + kHeaderLen <= buf_.size()) {
      Header h{buf_[i], buf_[i + 1]};
      auto it = specs_.find(h);
      if (it == specs_.end()) {
        ++i;
        ++r.unknown_head;
        continue;
      }

      const size_t plen = it->second.length;
      const uint8_t ct = it->second.crc_type;
      const size_t clen = crc_len_of(ct);
      const size_t total = kHeaderLen + plen + clen;
      if (i + total > buf_.size()) {
        break;                            // 未收全，等下一批
      }

      bool crc_ok = true;
      if (ct == 1) {
        crc_ok = (crc8(&buf_[i], kHeaderLen + plen) == buf_[i + kHeaderLen + plen]);
      } else if (ct == 3) {
        crc_ok = (crc8_dallas(&buf_[i], kHeaderLen + plen) ==
          buf_[i + kHeaderLen + plen]);
      } else if (ct == 2) {
        const uint16_t want =
          static_cast<uint16_t>(buf_[i + kHeaderLen + plen]) |
          (static_cast<uint16_t>(buf_[i + kHeaderLen + plen + 1]) << 8);
        crc_ok = (crc16(&buf_[i], kHeaderLen + plen) == want);
      }
      if (!crc_ok) {
        ++r.crc_errors;
        ++i;                              // 校验失败只滑一字节
        continue;
      }

      const uint8_t seq = buf_[i + 2];
      if (has_seq_[h]) {
        if (seq != static_cast<uint8_t>(last_seq_[h] + 1)) {
          ++r.seq_gaps;
        }
      }
      has_seq_[h] = true;
      last_seq_[h] = seq;

      Frame f;
      f.head1 = h.first;
      f.head2 = h.second;
      f.seq = seq;
      f.payload.assign(
        buf_.begin() + static_cast<long>(i + kHeaderLen),
        buf_.begin() + static_cast<long>(i + kHeaderLen + plen));
      r.frames.push_back(std::move(f));

      i += total;
    }

    buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(i));
    return r;
  }

  void reset()
  {
    buf_.clear();
    last_seq_.clear();
    has_seq_.clear();
  }

private:
  std::map<Header, PacketSpec> specs_;
  std::vector<uint8_t> buf_;
  std::map<Header, uint8_t> last_seq_;
  std::map<Header, bool> has_seq_;
};

// ---------------------------------------------------------------------------
// 数据统一化：POD 结构体 <-> 字节流（template + union）
//
//   struct MyCmd { int16_t a; int16_t b; };
//   usart::to_bytes(cmd, payload, true);           // true = 大端
//   usart::from_bytes<MyCmd>(payload, cmd, true);
// ---------------------------------------------------------------------------
template<typename T>
union PodUnion
{
  T value;
  uint8_t bytes[sizeof(T)];
};

template<typename T, size_t W = sizeof(T)>
inline void to_bytes(const T & value, std::vector<uint8_t> & out, bool big_endian)
{
  static_assert(std::is_trivially_copyable<T>::value, "T 必须是 POD");
  static_assert(W > 0 && sizeof(T) % W == 0, "结构体必须是 N 个等宽字段");
  PodUnion<T> u;
  std::memset(&u, 0, sizeof(u));
  u.value = value;
  out.resize(sizeof(T));
  for (size_t c = 0; c < sizeof(T); c += W) {
    for (size_t k = 0; k < W; ++k) {
      out[c + k] = big_endian ? u.bytes[c + W - 1 - k] : u.bytes[c + k];
    }
  }
}

template<typename T, size_t W = sizeof(T)>
inline bool from_bytes(const std::vector<uint8_t> & in, T & value, bool big_endian)
{
  static_assert(std::is_trivially_copyable<T>::value, "T 必须是 POD");
  static_assert(W > 0 && sizeof(T) % W == 0, "结构体必须是 N 个等宽字段");
  if (in.size() != sizeof(T)) {return false;}
  PodUnion<T> u;
  std::memset(&u, 0, sizeof(u));
  for (size_t c = 0; c < sizeof(T); c += W) {
    for (size_t k = 0; k < W; ++k) {
      u.bytes[c + k] = big_endian ? in[c + W - 1 - k] : in[c + k];
    }
  }
  value = u.value;
  return true;
}

// 按字段宽度整体翻转（给节点用：host <-> 网络字节序）
inline void swap_field_endian(std::vector<uint8_t> & v, size_t width)
{
  if (width < 2 || v.empty() || v.size() % width != 0) {return;}
  for (size_t c = 0; c < v.size(); c += width) {
    for (size_t k = 0; k < width / 2; ++k) {
      std::swap(v[c + k], v[c + width - 1 - k]);
    }
  }
}

}  // namespace usart

#endif  // ROS2_UNIVERSAL_SERIAL__USART_HPP_
