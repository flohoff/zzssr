#pragma once
#include <cstddef>
#include <cstdint>

namespace ssrz {

/// Bit reader over a byte buffer, most significant bit first.
///
/// SSRZ fields have arbitrary widths and are packed without any alignment, so
/// everything above the RTCM3 framing is read through this class.
///
/// Errors are sticky: reading past the end returns 0 and clears ok(). This lets
/// a caller read several fields and check once, but any loop whose length comes
/// from the data must check ok() to terminate on corrupt input.
///
/// The reader does not own the buffer; it must outlive the reader.
class BitReader {
public:
  BitReader(const uint8_t *data, size_t size) : data_(data), bits_(size * 8) {}

  /// Read an unsigned integer of n bits (0 <= n <= 64). n == 0 yields 0,
  /// which occurs for Rice remainders with bin size parameter 0.
  uint64_t u(unsigned n) {
    if (n > 64 || n > bits_ - pos_) {
      ok_ = false;
      pos_ = bits_; // all further reads fail as well
      return 0;
    }
    uint64_t v = 0;
    for (; n; --n, ++pos_)
      v = v << 1 | (data_[pos_ / 8] >> (7 - pos_ % 8) & 1);
    return v;
  }

  /// Read a prefix coded unsigned integer, written PC(n, db, nmax) in the spec.
  ///
  /// The number is a chain of bit blocks. The first block has n bits. A block
  /// of all ones is an escape: it adds its largest value (2^bits - 1) to the
  /// result and announces another block, which is db bits wider than the one
  /// before, but never wider than nmax (0 = no limit). The first block that is
  /// not all ones adds its value and ends the number.
  ///
  /// Examples:
  ///  - PC(1,0) is unary: 0 = "0", 3 = "1110"
  ///  - PC(2,1,5): 2 = "10", 3 = "11 000", 10 = "11 111 0000"
  uint64_t prefix(unsigned n, unsigned db, unsigned nmax = 0) {
    uint64_t base = 0;
    for (;;) {
      uint64_t v = u(n);
      if (!ok_)
        return 0;
      uint64_t escape = n < 64 ? (uint64_t{1} << n) - 1 : ~uint64_t{0};
      if (v != escape)
        return base + v;
      base += escape;
      n += db;
      if (nmax && n > nmax)
        n = nmax;
    }
  }

  /// False once any read went past the end of the buffer.
  bool ok() const { return ok_; }
  /// Bits consumed so far.
  size_t pos() const { return pos_; }
  /// Bits not yet consumed.
  size_t left() const { return bits_ - pos_; }

private:
  const uint8_t *data_;
  size_t bits_; // buffer size in bits
  size_t pos_ = 0;
  bool ok_ = true;
};

} // namespace ssrz
