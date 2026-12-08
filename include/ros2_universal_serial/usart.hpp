// =============================================================================
// usart.hpp  ——  统一串口帧 + 包编解码工具（不依赖 ROS）
//
// 设计：每个「包」自带一套帧头，帧头即包类型标识；长度不在帧里，
//       由收发双方按「帧头 -> 长度」映射得知（配置驱动）。
//
//   每个包的 payload 可以定长，也可以变长（变长需要帧里带 len 字节）。
//
//   帧信封可配置（见 Envelope）：
//
//   ┌───────┬───────┬─────────┬───────────────┬──────────┬────────┐
//   │ head1 │ head2 │ [len]   │    payload    │   crc    │ [end]  │
//   │  1B   │  1B   │ [seq]   │   length 字节  │ 0/1/2 B  │ [1B]   │
//   └───────┴───────┴─────────┴───────────────┴──────────┴────────┘
//
//   [len] / [seq] 是否出现、谁在前，由 Envelope 决定
//   [end] 帧尾字节，可选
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

// 帧信封：seq / len / 帧尾 是否出现、顺序如何
struct Envelope
{
  bool has_seq{true};      // 帧里带不带序列号
  bool has_len{false};     // 帧里带不带长度字节
  bool len_first{false};   // 两者都有时，len 是否排在 seq 前面
  uint8_t end_byte{0};     // 帧尾字节，0 = 不加

  size_t header_len() const
  {
    return 2 + (has_len ? 1 : 0) + (has_seq ? 1 : 0);
  }
  size_t tail_len() const {return end_byte ? 1 : 0;}
};

// 一个包的静态描述：payload 长度 + 校验类型
struct PacketSpec
{
  // 0 = 变长（用帧里的 len 字节，要求 envelope.has_len = true）
  // >0 = 定长
  uint8_t length{0};
  uint8_t crc_type{2};      // 0 无 / 1 CRC8/ATM / 2 CRC16/MODBUS / 3 CRC8/Dallas
  uint8_t crc_range{0};     // 0 = 覆盖 head..payload（整帧）
                            // 1 = 只覆盖 payload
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
  uint8_t crc_range{0};
  std::vector<uint8_t> payload;
};

inline Header header_of(const Frame & f) {return {f.head1, f.head2};}

/// 组帧：head1 head2 seq payload crc16
inline std::vector<uint8_t> encode_frame(
  uint8_t head1, uint8_t head2, uint8_t seq,
  const std::vector<uint8_t> & payload, uint8_t crc_type, uint8_t crc_range,
  const Envelope & env)
{
  const uint8_t len = static_cast<uint8_t>(payload.size());

  std::vector<uint8_t> f;
  f.reserve(payload.size() + env.header_len() + 2 + env.tail_len());
  f.push_back(head1);
  f.push_back(head2);
  if (env.has_len && env.len_first) {f.push_back(len);}
  if (env.has_seq) {f.push_back(seq);}
  if (env.has_len && !env.len_first) {f.push_back(len);}
  f.insert(f.end(), payload.begin(), payload.end());

  const uint8_t * crc_data = (crc_range == 1) ? payload.data() : f.data();
  const size_t crc_n = (crc_range == 1) ? payload.size() : f.size();

  if (crc_type == 1) {
    f.push_back(crc8(crc_data, crc_n));
  } else if (crc_type == 3) {
    f.push_back(crc8_dallas(crc_data, crc_n));
  } else if (crc_type == 2) {
    const uint16_t c = crc16(crc_data, crc_n);
    f.push_back(static_cast<uint8_t>(c & 0xFF));
    f.push_back(static_cast<uint8_t>((c >> 8) & 0xFF));
  }
  if (env.end_byte) {f.push_back(env.end_byte);}
  return f;
}

// ---------------------------------------------------------------------------
// 拆帧器
//
// 必须先 set_packets() 告诉它「哪些帧头、payload 多少字节、什么校验」，
// 再 set_envelope() 告诉它「帧里有没有 len/seq、谁在前、有没有帧尾」。
// ---------------------------------------------------------------------------
class Parser
{
public:
  struct Result
  {
    std::vector<Frame> frames;
    size_t crc_errors{0};
    size_t seq_gaps{0};
    size_t unknown_head{0};
    size_t len_mismatch{0};     // 帧内长度字节与配置不符的次数
    size_t bad_tail{0};         // 帧尾字节不匹配的次数
  };

  void set_packets(const std::map<Header, PacketSpec> & specs)
  {
    specs_ = specs;
    reset();
  }

  void set_envelope(const Envelope & env)
  {
    env_ = env;
    reset();
  }

  const Envelope & envelope() const {return env_;}
  bool empty() const {return specs_.empty();}

  Result feed(const uint8_t * data, size_t n)
  {
    Result r;
    if (specs_.empty()) {return r;}

    buf_.insert(buf_.end(), data, data + n);
    size_t i = 0;

    while (i + 2 <= buf_.size()) {
      Header h{buf_[i], buf_[i + 1]};
      auto it = specs_.find(h);
      if (it == specs_.end()) {
        ++i;
        ++r.unknown_head;
        continue;
      }

      const PacketSpec & spec = it->second;
      size_t plen = spec.length;
      const uint8_t ct = spec.crc_type;
      const size_t clen = crc_len_of(ct);

      // 逐字节走到 payload 起点，同时取出 len / seq
      size_t p = i + 2;
      uint8_t len_byte = 0;
      uint8_t seq = 0;
      bool short_of_header = false;

      auto take = [&](uint8_t & out) -> bool {
          if (p >= buf_.size()) {short_of_header = true; return false;}
          out = buf_[p++];
          return true;
        };

      if (env_.has_len && env_.len_first) {if (!take(len_byte)) {break;}}
      if (env_.has_seq) {if (!take(seq)) {break;}}
      if (env_.has_len && !env_.len_first) {if (!take(len_byte)) {break;}}

      if (spec.length == 0) {
        // 变长：用帧里的长度字节
        if (!env_.has_len) {
          ++r.len_mismatch;      // 配置错误：变长但帧里没有长度字节
          ++i;
          continue;
        }
        plen = len_byte;
        if (plen > kMaxPayload) {
          ++r.len_mismatch;
          ++i;
          continue;
        }
      } else if (env_.has_len && len_byte != plen) {
        ++r.len_mismatch;
        ++i;
        continue;
      }

      const size_t total = (p - i) + plen + clen + env_.tail_len();
      if (i + total > buf_.size()) {
        break;                          // 未收全
      }

      // CRC 覆盖 head..payload（不含 crc、不含帧尾）
      bool crc_ok = true;
      const size_t crc_off = p + plen;
      const uint8_t * crc_base = (spec.crc_range == 1) ? &buf_[p] : &buf_[i];
      const size_t crc_n = (spec.crc_range == 1) ? plen : (crc_off - i);
      if (ct == 1) {
        crc_ok = (crc8(crc_base, crc_n) == buf_[crc_off]);
      } else if (ct == 3) {
        crc_ok = (crc8_dallas(crc_base, crc_n) == buf_[crc_off]);
      } else if (ct == 2) {
        const uint16_t want =
          static_cast<uint16_t>(buf_[crc_off]) |
          (static_cast<uint16_t>(buf_[crc_off + 1]) << 8);
        crc_ok = (crc16(crc_base, crc_n) == want);
      }
      if (!crc_ok) {
        ++r.crc_errors;
        ++i;
        continue;
      }

      // 帧尾
      if (env_.end_byte && buf_[i + total - 1] != env_.end_byte) {
        ++r.bad_tail;
        ++i;
        continue;
      }

      // 序列号连续性
      if (env_.has_seq) {
        if (has_seq_[h] && seq != static_cast<uint8_t>(last_seq_[h] + 1)) {
          ++r.seq_gaps;
        }
        has_seq_[h] = true;
        last_seq_[h] = seq;
      }

      Frame f;
      f.head1 = h.first;
      f.head2 = h.second;
      f.seq = seq;
      f.crc_type = ct;
      f.crc_range = spec.crc_range;
      f.payload.assign(
        buf_.begin() + static_cast<long>(p),
        buf_.begin() + static_cast<long>(p + plen));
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
  Envelope env_;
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
