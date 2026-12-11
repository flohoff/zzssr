#include "spartn/crc.hpp"

namespace spartn {

namespace {

/// Register widths of the checks in bits.
enum Width : unsigned {
  kWidth4 = 4,
  kWidth8 = 8,
  kWidth16 = 16,
  kWidth24 = 24,
  kWidth32 = 32
};

/// Generator polynomials without their top bit.
enum Polynomial : uint32_t {
  kPolynomial4 = 0x09,
  kPolynomial8 = 0x07,
  kPolynomial16 = 0x1021,
  kPolynomial24 = 0x864CFB,
  kPolynomial32 = 0x04C11DB7
};

/// Start value and final exclusive-or of the register.
enum Register : uint32_t { kZeros = 0, kOnes = 0xFFFFFFFF };

/// The bits of a byte are numbered 0 to kLastBit.
enum ByteBits : int { kBitsPerByte = 8, kLastBit = 7 };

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
  const uint32_t mask = width == kWidth32 ? kOnes : (1u << width) - 1;
  uint32_t crc = init;
  for (size_t i = 0; i < size; ++i) {
    for (int b = 0; b < kBitsPerByte; ++b) {
      unsigned in = reflect ? data[i] >> b & 1 : data[i] >> (kLastBit - b) & 1;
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
  return static_cast<uint8_t>(
      checksum(kWidth4, kPolynomial4, kZeros, kZeros, true, data, size));
}

uint32_t crc(int type, const uint8_t *data, size_t size) {
  switch (type) {
  case kCrc8:
    return checksum(kWidth8, kPolynomial8, kZeros, kZeros, false, data, size);
  case kCrc16:
    return checksum(kWidth16, kPolynomial16, kZeros, kZeros, false, data, size);
  case kCrc24:
    return checksum(kWidth24, kPolynomial24, kZeros, kZeros, false, data, size);
  default:
    return checksum(kWidth32, kPolynomial32, kOnes, kOnes, false, data, size);
  }
}

} // namespace spartn
