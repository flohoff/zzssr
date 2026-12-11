#include "spartn/debug.hpp"
#include "spartn/frame.hpp"
#include "ssrz/bits.hpp"

#include <cstdarg>
#include <cstdio>

namespace spartn {

namespace {

/// Layout of the first payload bits of the messages we send.
enum PayloadBits : unsigned {
  kSiouBits = 9,
  kEosBits = 1,
  kAiouBits = 4,
  kReservedBits = 1,
  kAreaCountBits = 5
};

/// Seconds of the half day that a 16 bit time tag counts.
enum : unsigned { kHalfDay = 43200 };

const char *systemName(int subtype) {
  static const char *const kNames[] = {"GPS", "GLONASS", "Galileo", "BeiDou",
                                       "QZSS"};
  return subtype >= 0 && subtype < 5 ? kNames[subtype] : "?";
}

const char *crcName(int crcType) {
  static const char *const kNames[] = {"CRC-8", "CRC-16", "CRC-24", "CRC-32"};
  return crcType >= 0 && crcType < 4 ? kNames[crcType] : "?";
}

std::string format(const char *pattern, ...)
    __attribute__((format(printf, 1, 2)));

std::string format(const char *pattern, ...) {
  char text[256];
  va_list arguments;
  va_start(arguments, pattern);
  std::vsnprintf(text, sizeof text, pattern, arguments);
  va_end(arguments);
  return text;
}

/// Kind of message and the fields that start its payload.
std::string content(const Frame &f) {
  ssrz::BitReader r(f.payload.data(), f.payload.size());
  switch (f.type) {
  case kOrbitClockBias: {
    unsigned siou = static_cast<unsigned>(r.u(kSiouBits));
    unsigned eos = static_cast<unsigned>(r.u(kEosBits));
    return format("OCB %s, SIOU %u, end of set %u", systemName(f.subtype), siou,
                  eos);
  }
  case kAtmosphere:
  case kAreaDefinition: {
    unsigned siou = static_cast<unsigned>(r.u(kSiouBits));
    unsigned aiou = static_cast<unsigned>(r.u(kAiouBits));
    r.u(kReservedBits);
    unsigned areas = static_cast<unsigned>(r.u(kAreaCountBits)) + 1;
    if (f.type == kAreaDefinition)
      return format("GAD, SIOU %u, AIOU %u, %u areas", siou, aiou, areas);
    return format("HPAC %s, SIOU %u, AIOU %u, %u areas", systemName(f.subtype),
                  siou, aiou, areas);
  }
  default:
    return format("type %d", f.type);
  }
}

} // namespace

std::vector<std::string> describe(const std::vector<uint8_t> &bytes) {
  std::vector<std::string> lines;
  size_t at = 0;
  while (at < bytes.size()) {
    Frame f;
    size_t size = decodeFrame(bytes.data() + at, bytes.size() - at, f);
    if (!size) {
      lines.push_back(
          format("%zu bytes that are not a frame", bytes.size() - at));
      break;
    }
    at += size;
    std::string tag;
    if (f.fullTimeTag) {
      gnss::GpsTime t{static_cast<int64_t>(f.timeTag) + kTimeTagOrigin, 0};
      tag = format("time tag type 1 (32 bit) %u = week %d second %.0f",
                   f.timeTag, t.week(), t.tow());
    } else {
      tag = format("time tag type 0 (16 bit) %u of the half day (%u s)",
                   f.timeTag, static_cast<unsigned>(kHalfDay));
    }
    lines.push_back(format("%d-%d %s: %s, solution %d, processor %d, %s, "
                           "payload %zu bytes",
                           f.type, f.subtype, content(f).c_str(), tag.c_str(),
                           f.solutionId, f.processorId, crcName(f.crcType),
                           f.payload.size()));
  }
  return lines;
}

} // namespace spartn
