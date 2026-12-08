#include "ros2_universal_serial/protocol/protocol_manager.hpp"

#include <cstring>

#include "ros2_universal_serial/protocol/crc.hpp"

namespace serial_driver
{

ProtocolManager::ProtocolManager(const ProtocolConfig & cfg)
: cfg_(cfg) {}

std::vector<uint8_t> ProtocolManager::build(const Frame & f) const
{
  std::vector<uint8_t> out;
  out.reserve(kFrameHeaderSize + f.payload.size() + 2);
  out.push_back(cfg_.sof);
  out.push_back(cfg_.version);
  out.push_back(f.id);
  out.push_back(f.seq);
  out.push_back(static_cast<uint8_t>(f.payload.size()));
  out.insert(out.end(), f.payload.begin(), f.payload.end());

  const uint8_t * base = (cfg_.crc_range == CrcRange::kPayload)
    ? f.payload.data() : out.data();
  const size_t n = (cfg_.crc_range == CrcRange::kPayload)
    ? f.payload.size() : out.size();

  const size_t clen = crc_length(cfg_.crc_type);
  const uint16_t c = crc_compute(cfg_.crc_type, base, n);
  for (size_t i = 0; i < clen; ++i) {
    out.push_back(static_cast<uint8_t>((c >> (8 * i)) & 0xFF));
  }
  return out;
}

ProtocolManager::ParseResult ProtocolManager::feed(const uint8_t * data, size_t n)
{
  ParseResult r;
  buf_.insert(buf_.end(), data, data + n);

  const size_t clen = crc_length(cfg_.crc_type);
  size_t i = 0;

  while (i + kFrameHeaderSize <= buf_.size()) {
    if (buf_[i] != cfg_.sof) {
      ++i;
      ++r.resync_bytes;
      continue;
    }
    if (buf_[i + 1] != cfg_.version) {
      ++r.version_errors;
      ++i;
      continue;
    }

    const size_t plen = buf_[i + 4];
    if (plen > cfg_.max_payload) {
      ++r.len_errors;
      ++i;
      continue;
    }

    const size_t total = kFrameHeaderSize + plen + clen;
    if (i + total > buf_.size()) {break;}      // 半包

    const size_t crc_off = i + kFrameHeaderSize + plen;
    const uint8_t * base = (cfg_.crc_range == CrcRange::kPayload)
      ? &buf_[i + kFrameHeaderSize] : &buf_[i];
    const size_t cn = (cfg_.crc_range == CrcRange::kPayload)
      ? plen : (crc_off - i);

    const uint16_t want = crc_compute(cfg_.crc_type, base, cn);
    bool ok = true;
    for (size_t k = 0; k < clen; ++k) {
      if (buf_[crc_off + k] != ((want >> (8 * k)) & 0xFF)) {ok = false; break;}
    }
    if (!ok) {
      ++r.crc_errors;
      ++i;
      continue;
    }

    Frame f;
    f.id = buf_[i + 2];
    f.seq = buf_[i + 3];
    f.payload.assign(
      buf_.begin() + static_cast<long>(i + kFrameHeaderSize),
      buf_.begin() + static_cast<long>(i + kFrameHeaderSize + plen));
    r.frames.push_back(std::move(f));
    i += total;
  }

  buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(i));
  return r;
}

void ProtocolManager::reset()
{
  buf_.clear();
}

}
