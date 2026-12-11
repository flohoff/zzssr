#include "spartn/frame.hpp"
#include "spartn/bit_writer.hpp"
#include "spartn/crc.hpp"

namespace spartn {

namespace {
constexpr uint8_t kPreamble = 0x73;
constexpr size_t kMaxPayload = 1023;
} // namespace

std::vector<uint8_t> encodeFrame(int type, int subtype,
                                 const gnss::GpsTime &time, int solutionId,
                                 int processorId,
                                 const std::vector<uint8_t> &payload,
                                 int crcType, bool fullTimeTag) {
  BitWriter w;
  w.put(kPreamble, 8);
  w.put(type, 7);
  w.put(payload.size(), 10);
  w.flag(false); // not encrypted
  w.put(crcType, 2);
  // The check covers the 20 bits above and four zero bits.
  const std::vector<uint8_t> &head = w.bytes();
  uint8_t first[3] = {head[1], head[2], static_cast<uint8_t>(head[3] & 0xF0)};
  w.put(crc4(first, 3), 4);

  w.put(subtype, 4);
  w.flag(fullTimeTag);
  const uint64_t tag = static_cast<uint64_t>(time.sec - kTimeTagOrigin);
  if (fullTimeTag)
    w.put(tag, 32);
  else
    w.put(tag % 43200, 16);
  w.put(solutionId, 7);
  w.put(processorId, 4);

  std::vector<uint8_t> frame = w.bytes();
  frame.insert(frame.end(), payload.begin(), payload.end());
  uint32_t check = crc(crcType, frame.data() + 1, frame.size() - 1);
  for (size_t i = crcSize(crcType); i-- > 0;)
    frame.push_back(static_cast<uint8_t>(check >> 8 * i));
  return frame;
}

size_t decodeFrame(const uint8_t *data, size_t size, Frame &frame) {
  if (size < 8 || data[0] != kPreamble)
    return 0;
  const unsigned head = data[1] << 16 | data[2] << 8 | data[3];
  const int type = head >> 17 & 0x7F;
  const size_t length = head >> 7 & 0x3FF;
  const bool encrypted = head >> 6 & 1;
  const int crcType = head >> 4 & 3;
  uint8_t first[3] = {data[1], data[2], static_cast<uint8_t>(data[3] & 0xF0)};
  if (encrypted || (head & 0xF) != crc4(first, 3))
    return 0;
  // subtype 4, time tag type 1, then the tag
  const bool full = data[4] >> 3 & 1;
  const size_t description = full ? 6 : 4;
  const size_t total = 4 + description + length + crcSize(crcType);
  if (size < total || length > kMaxPayload)
    return 0;
  uint32_t expected = 0;
  for (size_t i = 0; i < crcSize(crcType); ++i)
    expected = expected << 8 | data[total - crcSize(crcType) + i];
  if (expected != crc(crcType, data + 1, total - 1 - crcSize(crcType)))
    return 0;

  // the description is a bit string: 4 + 1 + (16 or 32) + 7 + 4 bits
  uint64_t bits = 0;
  for (size_t i = 0; i < description; ++i)
    bits = bits << 8 | data[4 + i];
  const unsigned tagBits = full ? 32 : 16;
  frame.type = type;
  frame.crcType = crcType;
  frame.fullTimeTag = full;
  frame.subtype = static_cast<int>(bits >> (description * 8 - 4));
  frame.timeTag = static_cast<uint32_t>(bits >> 11 & ((1ull << tagBits) - 1));
  frame.solutionId = static_cast<int>(bits >> 4 & 0x7F);
  frame.processorId = static_cast<int>(bits & 0xF);
  frame.payload.assign(data + 4 + description, data + 4 + description + length);
  return total;
}

} // namespace spartn
