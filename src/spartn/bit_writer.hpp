#pragma once
/// \file
/// Bit packing for SPARTN messages.

#include <cstddef>
#include <cstdint>
#include <vector>

namespace spartn {

/// Appends fields of 1 to 64 bits, most significant bit first, without any
/// alignment. The counterpart of the reader the SSRZ side uses.
class BitWriter {
public:
  /// Append the lowest `bits` bits of `value`.
  void put(uint64_t value, unsigned bits) {
    for (unsigned i = bits; i-- > 0;)
      bit(value >> i & 1);
  }
  void flag(bool value) { put(value, 1); }

  /// Number of bits written so far.
  size_t size() const { return size_; }

  /// The data; the last byte is padded with zero bits.
  const std::vector<uint8_t> &bytes() const { return bytes_; }

private:
  void bit(unsigned value) {
    if (size_ % 8 == 0)
      bytes_.push_back(0);
    if (value)
      bytes_.back() |= 0x80 >> size_ % 8;
    ++size_;
  }

  std::vector<uint8_t> bytes_;
  size_t size_ = 0;
};

} // namespace spartn
