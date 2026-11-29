#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ssrz {

/// CRC-24Q as used by RTCM3 (polynomial 0x1864CFB, start value 0, no final
/// XOR). Computed over the frame header and payload.
uint32_t crc24q(const uint8_t *data, size_t size);

/// Incremental RTCM3 deframer.
///
/// A frame is
///     0xD3 | 6 zero bits | 10 bit length | payload | 24 bit CRC
///
/// The input may arrive in arbitrary pieces and may be damaged: DAB reception
/// drops and corrupts data. The preamble byte also occurs inside payloads, so
/// a candidate frame is only accepted if its CRC matches; otherwise the parser
/// advances by a single byte and searches again. Advancing by the claimed
/// length instead would lose real frames hidden behind a false preamble.
///
/// Usage: feed() a chunk, then call next() until it returns false.
class FrameParser {
public:
  /// Append input data.
  void feed(const uint8_t *data, size_t size);

  /// Extract the payload of the next valid frame.
  ///
  /// Returns false if more input is needed. Pass eof = true after the last
  /// feed(): a candidate frame that is longer than the remaining data is then
  /// skipped instead of waited for.
  bool next(std::vector<uint8_t> &payload, bool eof = false);

  /// Number of candidate frames rejected by their CRC, false preambles
  /// included.
  size_t badCrc() const { return badCrc_; }
  /// Number of bytes that did not belong to any valid frame.
  size_t skipped() const { return skipped_; }

private:
  std::vector<uint8_t> buf_; // unconsumed input starts at pos_
  size_t pos_ = 0;
  size_t badCrc_ = 0;
  size_t skipped_ = 0;
};

/// SSRZ message number x (as in "ZM00x") of an RTCM3 payload.
///
/// Returns 0 if the payload is not RTCM message 4090 sub type 7, which is how
/// SSRZ is embedded into RTCM3.
int messageNumber(const std::vector<uint8_t> &payload);

} // namespace ssrz
