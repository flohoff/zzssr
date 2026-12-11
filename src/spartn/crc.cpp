#include "spartn/crc.hpp"

namespace spartn {

namespace {

/// A CRC computed bit by bit, which is plenty fast for messages of a few
/// hundred bytes once a second.
///
/// \param width    register width in bits
/// \param poly     generator polynomial without its top bit
/// \param reflect  bits of every input byte are taken least significant first
///                 and the result is bit reversed
uint32_t checksum(unsigned width, uint32_t poly, uint32_t init, uint32_t final,
                  bool reflect, const uint8_t *data, size_t size) {
  const uint32_t top = 1u << (width - 1);
  const uint32_t mask = width == 32 ? 0xFFFFFFFFu : (1u << width) - 1;
  uint32_t crc = init;
  for (size_t i = 0; i < size; ++i) {
    for (int b = 0; b < 8; ++b) {
      unsigned in = reflect ? data[i] >> b & 1 : data[i] >> (7 - b) & 1;
      bool feedback = ((crc & top) != 0) != (in != 0);
      crc = crc << 1 & mask;
      if (feedback)
        crc ^= poly;
    }
  }
  if (reflect) {
    uint32_t reversed = 0;
    for (unsigned b = 0; b < width; ++b)
      reversed |= (crc >> b & 1) << (width - 1 - b);
    crc = reversed;
  }
  return (crc ^ final) & mask;
}

} // namespace

uint8_t crc4(const uint8_t *data, size_t size) {
  return static_cast<uint8_t>(checksum(4, 0x09, 0, 0, true, data, size));
}

uint32_t crc(int type, const uint8_t *data, size_t size) {
  switch (type) {
  case 0:
    return checksum(8, 0x07, 0, 0, false, data, size);
  case 1:
    return checksum(16, 0x1021, 0, 0, false, data, size);
  case 2:
    return checksum(24, 0x864CFB, 0, 0, false, data, size);
  default:
    return checksum(32, 0x04C11DB7, 0xFFFFFFFF, 0xFFFFFFFF, false, data, size);
  }
}

} // namespace spartn
