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
  kAreaCountBits = 5,
  kAreaIdBits = 8,
  kLatitudeBits = 11,
  kLongitudeBits = 12,
  kNodeCountBits = 3,
  kSpacingBits = 5
};

/// Resolution of the area fields [deg].
constexpr double kAreaStep = 0.1;
constexpr double kLatitudeOrigin = -90, kLongitudeOrigin = -180;

/// Areas of a GAD message that are listed.
enum : unsigned { kMaxListed = 4 };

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
    if (f.type == kAreaDefinition) {
      std::string list;
      for (unsigned i = 0; i < areas && i < kMaxListed; ++i) {
        unsigned id = static_cast<unsigned>(r.u(kAreaIdBits));
        double lat = kLatitudeOrigin + kAreaStep * r.u(kLatitudeBits);
        double lon = kLongitudeOrigin + kAreaStep * r.u(kLongitudeBits);
        unsigned rows = static_cast<unsigned>(r.u(kNodeCountBits)) + 1;
        unsigned columns = static_cast<unsigned>(r.u(kNodeCountBits)) + 1;
        double dlat = kAreaStep * (r.u(kSpacingBits) + 1);
        double dlon = kAreaStep * (r.u(kSpacingBits) + 1);
        list += format("%s area %u NW %.1f/%.1f, %ux%u nodes, %.1f/%.1f deg",
                       i ? ";" : "", id, lat, lon, rows, columns, dlat, dlon);
      }
      return format("GAD, SIOU %u, AIOU %u, %u areas:%s", siou, aiou, areas,
                    list.c_str());
    }
    // the areas differ in size; only the first is named
    return format("HPAC %s, SIOU %u, AIOU %u, %u areas, first area %u",
                  systemName(f.subtype), siou, aiou, areas,
                  static_cast<unsigned>(r.u(kAreaIdBits)));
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

std::vector<std::string> hexdump(const std::vector<uint8_t> &bytes) {
  std::vector<std::string> lines;
  size_t at = 0;
  while (at < bytes.size()) {
    Frame f;
    size_t size = decodeFrame(bytes.data() + at, bytes.size() - at, f);
    bool frame = size != 0;
    if (!frame)
      size = bytes.size() - at;
    std::string line =
        frame ? format("%d-%d %s:", f.type, f.subtype, content(f).c_str())
              : std::string("not a frame:");
    for (size_t i = 0; i < size; ++i)
      line += format(" %02x", bytes[at + i]);
    lines.push_back(line);
    at += size;
  }
  return lines;
}

} // namespace spartn
