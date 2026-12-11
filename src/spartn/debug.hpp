#pragma once
/// \file
/// Readable descriptions of SPARTN frames, for debugging what is sent.

#include <cstdint>
#include <string>
#include <vector>

namespace spartn {

/// One line per frame of the byte string: message type and subtype, time tag
/// (kind, value and as GPS week and second), solution and processor id,
/// check, size and the first fields of the payload. Bytes that are not a
/// frame end the list with a line saying so.
std::vector<std::string> describe(const std::vector<uint8_t> &bytes);

} // namespace spartn
