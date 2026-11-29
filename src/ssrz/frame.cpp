#include "ssrz/frame.hpp"
#include "ssrz/bits.hpp"

namespace ssrz {

uint32_t crc24q(const uint8_t *data, size_t size) {
  uint32_t crc = 0;
  for (size_t i = 0; i < size; ++i) {
    crc ^= uint32_t{data[i]} << 16;
    for (int b = 0; b < 8; ++b) {
      crc <<= 1;
      if (crc & 0x1000000)
        crc ^= 0x1864CFB;
    }
  }
  return crc & 0xFFFFFF;
}

void FrameParser::feed(const uint8_t *data, size_t size) {
  // drop what was consumed, so the buffer stays small
  buf_.erase(buf_.begin(), buf_.begin() + pos_);
  pos_ = 0;
  buf_.insert(buf_.end(), data, data + size);
}

bool FrameParser::next(std::vector<uint8_t> &payload, bool eof) {
  while (pos_ < buf_.size()) {
    const uint8_t *p = buf_.data() + pos_;
    size_t avail = buf_.size() - pos_;
    if (p[0] != 0xD3 || (avail > 1 && (p[1] & 0xFC))) {
      ++pos_;
      ++skipped_;
      continue;
    }
    size_t len = avail >= 3 ? (size_t{p[1]} & 3) << 8 | p[2] : 0;
    if (avail < 3 || avail < len + 6) {
      if (!eof)
        return false;
      ++pos_;
      ++skipped_;
      continue;
    }
    // the CRC trails the payload, big endian
    uint32_t want = uint32_t{p[len + 3]} << 16 | p[len + 4] << 8 | p[len + 5];
    if (crc24q(p, len + 3) != want) {
      ++pos_;
      ++skipped_;
      ++badCrc_;
      continue;
    }
    payload.assign(p + 3, p + 3 + len);
    pos_ += len + 6;
    return true;
  }
  return false;
}

int messageNumber(const std::vector<uint8_t> &payload) {
  BitReader r(payload.data(), payload.size());
  if (r.u(12) != 4090 || r.u(4) != 7)
    return 0;
  // message type indicator, coded as message number - 1
  uint64_t indicator = r.prefix(2, 1, 5);
  return r.ok() ? static_cast<int>(indicator) + 1 : 0;
}

} // namespace ssrz
