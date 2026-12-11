#pragma once
/// \file
/// The SPARTN transport layer: the frame around every message.
///
///     8 bit preamble 0x73
///     type 7, payload length 10 [bytes], encrypted 1, CRC type 2, check 4
///     subtype 4, time tag type 1, time tag 16 or 32, solution 7, processor 4
///     payload (padded to whole bytes)
///     CRC over everything but the preamble
///
/// Only unencrypted and unauthenticated frames are written. Reading accepts
/// such frames only as well; it exists for tests and tools.

#include "common/gps_time.hpp"
#include "spartn/crc.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace spartn {

/// GPS time of 2010-01-01 00:00:00 in seconds since the GPS epoch: the origin
/// of the 32 bit time tag.
constexpr int64_t kTimeTagOrigin = 946339200;

/// The CRC type used for frames: 24 bits, as the commercial services send.
constexpr int kDefaultCrc = kCrc24;

/// Message types of the format.
enum Type { kOrbitClockBias = 0, kAtmosphere = 1, kAreaDefinition = 2 };

/// The content of one frame.
struct Frame {
  int type = 0, subtype = 0;
  int crcType = kDefaultCrc;
  bool fullTimeTag = true; ///< 32 bit tag in seconds since 2010, else 16 bit
  uint32_t timeTag = 0;    ///< a 16 bit tag is the second of the half day
  int solutionId = 0, processorId = 0;
  std::vector<uint8_t> payload;
};

/// The frame as bytes. The time tag is the full 32 bit one of `time`, or with
/// `fullTimeTag` off the 16 bit second of the half day.
std::vector<uint8_t>
encodeFrame(int type, int subtype, const gnss::GpsTime &time, int solutionId,
            int processorId, const std::vector<uint8_t> &payload,
            int crcType = kDefaultCrc, bool fullTimeTag = true);

/// Read the frame at the start of the data.
/// \return the number of bytes it occupies, 0 if there is no complete frame
///         with correct checks; encrypted frames are not understood either
size_t decodeFrame(const uint8_t *data, size_t size, Frame &frame);

} // namespace spartn
