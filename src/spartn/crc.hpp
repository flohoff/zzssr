#pragma once
/// \file
/// The checksums of the SPARTN transport layer.

#include <cstddef>
#include <cstdint>

namespace spartn {

/// Frame check of the first three bytes of a message (TF006): 4 bits.
uint8_t crc4(const uint8_t *data, size_t size);

/// The check of a message as TF005 names it.
enum CrcType : int { kCrc8 = 0, kCrc16 = 1, kCrc24 = 2, kCrc32 = 3 };

/// Message check (TF018) of the type named in TF005.
uint32_t crc(int type, const uint8_t *data, size_t size);

/// Length of the check of a type in bytes: 1 to 4.
inline size_t crcSize(int type) {
  return static_cast<size_t>(type - kCrc8) + 1;
}

} // namespace spartn
