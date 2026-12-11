#include "receiver/ubx_monitor.hpp"

#include <cstdarg>
#include <cstdio>

namespace receiver {

namespace {

enum : uint8_t { kSync1 = 0xB5, kSync2 = 0x62 };
enum : size_t { kHeader = 6, kChecksum = 2, kMaxPayload = 4096 };

/// Message classes and ids.
enum : uint8_t {
  kClassRxm = 0x02,
  kIdCor = 0x34,
  kClassNav = 0x01,
  kIdSig = 0x43,
  kClassInf = 0x04,
  kClassMon = 0x0A,
  kIdComms = 0x36
};

/// UBX-MON-COMMS: the header, then 40 bytes for each port.
enum CommsLayout : size_t {
  kComPorts = 1,
  kComProtocols = 4,
  kComFirst = 8,
  kComBlock = 40,
  kComPortId = 0,
  kComRxBytes = 12,
  kComOverruns = 18,
  kComMessages = 20,
  kComSkipped = 36,
  kComProtocolCount = 4
};

/// The port number of USB in UBX-MON-COMMS (not in the manual) and the id
/// of SPARTN among the protocols.
enum : unsigned { kUsbPort = 0x0300, kCommsSpartn = 6 };

/// UBX-INF message ids, which carry text.
const char *const kInfNames[] = {"error", "warning", "notice", "test", "debug"};
enum : size_t { kInfMessages = 5, kInfMaxText = 200 };

/// UBX-RXM-COR payload: version, ebno, two reserved, statusInfo, msgType,
/// msgSubType.
enum CorLayout : size_t {
  kCorStatus = 4,
  kCorType = 8,
  kCorSubtype = 10,
  kCorLength = 12
};

/// statusInfo: protocol bits 4..0, error status bits 6..5, used bits 8..7.
enum StatusBits : unsigned {
  kProtocolShift = 0,
  kProtocolMask = 0x1F,
  kErrorShift = 5,
  kUsedShift = 7,
  kTwoBits = 3
};
enum Protocol : unsigned { kRtcm3 = 1, kSpartn = 2, kPmp = 29, kQzssL6 = 30 };
enum ErrorStatus : unsigned {
  kErrorUnknown = 0,
  kErrorFree = 1,
  kErroneous = 2
};
enum UsedStatus : unsigned { kUsedUnknown = 0, kNotUsed = 1, kUsed = 2 };

/// UBX-NAV-SIG: iTOW, version, number of signals, two reserved, then blocks.
enum SigLayout : size_t {
  kSigCount = 5,
  kSigFirst = 8,
  kSigBlock = 16,
  kSigGnss = 0,
  kSigSv = 1,
  kSigId = 2,
  kSigResidual = 4,
  kSigSource = 8,
  kSigFlags = 10
};
/// prRes of a signal is a count of this many metres.
constexpr double kResidualStep = 0.1;

/// sigFlags of a signal.
enum SigFlags : unsigned { kPrCorrUsed = 1u << 6, kCrCorrUsed = 1u << 7 };
/// Number of satellite systems and correction sources that are told apart.
enum : size_t { kGnssIds = 8, kSources = 16 };

uint16_t u16(const std::vector<uint8_t> &p, size_t at) {
  return static_cast<uint16_t>(p[at] | p[at + 1] << 8);
}

uint32_t u32(const std::vector<uint8_t> &p, size_t at) {
  return u16(p, at) | static_cast<uint32_t>(u16(p, at + 2)) << 16;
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

const char *protocolName(unsigned protocol) {
  switch (protocol) {
  case kRtcm3:
    return "RTCM3";
  case kSpartn:
    return "SPARTN";
  case kPmp:
    return "PMP";
  case kQzssL6:
    return "QZSS L6";
  default:
    return nullptr;
  }
}

const char *gnssName(size_t id) {
  static const char *const kNames[kGnssIds] = {
      "GPS", "SBAS", "Galileo", "BeiDou", "IMES", "QZSS", "GLONASS", "NavIC"};
  return id < kGnssIds ? kNames[id] : "?";
}

const char *sourceName(size_t source) {
  switch (source) {
  case 0:
    return "none";
  case 1:
    return "SBAS";
  case 2:
    return "BeiDou";
  case 3:
    return "RTCM2";
  case 4:
    return "RTCM3 OSR";
  case 5:
    return "RTCM3 SSR";
  case 6:
    return "SLAS";
  case 7:
    return "SPARTN";
  case 9:
    return "CLAS";
  case 10:
    return "LPP OSR";
  case 11:
    return "LPP SSR";
  case 12:
    return "HAS";
  default:
    return "other";
  }
}

/// The text of an information message: printable characters only, cut off if
/// long.
std::string text(const std::vector<uint8_t> &payload) {
  std::string out;
  for (uint8_t c : payload) {
    if (out.size() >= kInfMaxText) {
      out += "...";
      break;
    }
    if (c >= 0x20 && c < 0x7F)
      out += static_cast<char>(c);
  }
  return out;
}

} // namespace

std::string UbxMonitor::spartnName(int type, int subtype) {
  static const char *const kSystems[] = {"GPS", "GLONASS", "Galileo", "BeiDou",
                                         "QZSS"};
  std::string system =
      subtype >= 0 && subtype < 5 ? kSystems[subtype] : "subtype ?";
  switch (type) {
  case 0:
    return "OCB " + system;
  case 1:
    return "HPAC " + system;
  case 2:
    return "GAD";
  default:
    return format("type %d-%d", type, subtype);
  }
}

void UbxMonitor::correction(const std::vector<uint8_t> &p,
                            std::vector<std::string> &lines) {
  if (p.size() < kCorLength)
    return;
  uint32_t status = u32(p, kCorStatus);
  unsigned protocol = status >> kProtocolShift & kProtocolMask;
  unsigned error = status >> kErrorShift & kTwoBits;
  unsigned used = status >> kUsedShift & kTwoBits;
  int type = u16(p, kCorType), subtype = u16(p, kCorSubtype);

  std::string kind =
      protocol == kSpartn ? "SPARTN " + spartnName(type, subtype)
      : protocolName(protocol)
          ? format("%s message %d-%d", protocolName(protocol), type, subtype)
          : format("protocol %u message %d-%d", protocol, type, subtype);
  Counts &c = counts_[kind];
  if (error == kErroneous)
    ++c.erroneous;
  else if (used == kUsed)
    ++c.used;
  else if (used == kNotUsed)
    ++c.notUsed;
  else
    ++c.unknown;

  const char *errorText = error == kErrorFree   ? "error free"
                          : error == kErroneous ? "ERRONEOUS"
                                                : "error status unknown";
  const char *usedText = used == kUsed      ? "used"
                         : used == kNotUsed ? "NOT used"
                                            : "use unknown";
  std::string now = format("%s, %s", errorText, usedText);
  auto [it, fresh] = last_.emplace(kind, now);
  if (fresh || it->second != now) {
    lines.push_back(format("receiver took %s: %s%s%s", kind.c_str(),
                           now.c_str(), fresh ? "" : ", was ",
                           fresh ? "" : it->second.c_str()));
    it->second = now;
  }
}

void UbxMonitor::comms(const std::vector<uint8_t> &p) {
  if (p.size() < kComFirst)
    return;
  size_t ports = p[kComPorts];
  for (size_t i = 0; i < ports && kComFirst + (i + 1) * kComBlock <= p.size();
       ++i) {
    size_t at = kComFirst + i * kComBlock;
    if (u16(p, at + kComPortId) != kUsbPort)
      continue;
    uint32_t spartn = 0;
    for (size_t k = 0; k < kComProtocolCount; ++k)
      if (p[kComProtocols + k] == kCommsSpartn)
        spartn = u16(p, at + kComMessages + 2 * k);
    comms_.known = true;
    comms_.spartn = spartn;
    comms_.skipped = u32(p, at + kComSkipped);
    comms_.bytes = u32(p, at + kComRxBytes);
    comms_.overruns = u16(p, at + kComOverruns);
  }
}

void UbxMonitor::signals(const std::vector<uint8_t> &p) {
  if (p.size() < kSigFirst)
    return;
  size_t count = p[kSigCount];
  struct Group {
    int signals = 0, prCorr = 0, crCorr = 0;
    int source[kSources] = {};
  };
  Group groups[kGnssIds];
  std::string residual[kGnssIds];
  for (size_t i = 0; i < count && kSigFirst + (i + 1) * kSigBlock <= p.size();
       ++i) {
    size_t at = kSigFirst + i * kSigBlock;
    size_t gnss = p[at + kSigGnss], source = p[at + kSigSource];
    unsigned flags = u16(p, at + kSigFlags);
    if (gnss >= kGnssIds)
      continue;
    int16_t raw = static_cast<int16_t>(u16(p, at + kSigResidual));
    residual[gnss] +=
        format("%s%d/%d %+.1f", residual[gnss].empty() ? "" : ", ",
               p[at + kSigSv], p[at + kSigId], raw * kResidualStep);
    Group &g = groups[gnss];
    ++g.signals;
    if (source < kSources)
      ++g.source[source];
    g.prCorr += (flags & kPrCorrUsed) != 0;
    g.crCorr += (flags & kCrCorrUsed) != 0;
  }
  signals_.clear();
  residuals_.clear();
  for (size_t gnss = 0; gnss < kGnssIds; ++gnss)
    if (!residual[gnss].empty())
      residuals_.push_back(std::string("receiver pseudorange residuals ") +
                           gnssName(gnss) +
                           " (satellite/signal metres): " + residual[gnss]);
  for (size_t gnss = 0; gnss < kGnssIds; ++gnss) {
    const Group &g = groups[gnss];
    if (!g.signals)
      continue;
    signals_ += format("%s%s %d signals (", signals_.empty() ? "" : "; ",
                       gnssName(gnss), g.signals);
    bool first = true;
    for (size_t s = 0; s < kSources; ++s)
      if (g.source[s]) {
        signals_ +=
            format("%s%s %d", first ? "" : ", ", sourceName(s), g.source[s]);
        first = false;
      }
    signals_ += format("; code corrected %d, carrier corrected %d)", g.prCorr,
                       g.crCorr);
  }
}

std::string UbxMonitor::summary() const {
  std::string text;
  for (const auto &[kind, c] : counts_) {
    text +=
        format("%s%s: %d used", text.empty() ? "" : "; ", kind.c_str(), c.used);
    if (c.notUsed)
      text += format(", %d NOT used", c.notUsed);
    if (c.unknown)
      text += format(", %d use unknown", c.unknown);
    if (c.erroneous)
      text += format(", %d ERRONEOUS", c.erroneous);
  }
  return text;
}

void UbxMonitor::frame(uint8_t cls, uint8_t id,
                       const std::vector<uint8_t> &payload,
                       std::vector<std::string> &lines) {
  if (cls == kClassRxm && id == kIdCor)
    correction(payload, lines);
  else if (cls == kClassNav && id == kIdSig)
    signals(payload);
  else if (cls == kClassMon && id == kIdComms)
    comms(payload);
  else if (cls == kClassInf && id < kInfMessages)
    lines.push_back(std::string("receiver says (") + kInfNames[id] +
                    "): " + text(payload));
}

std::vector<std::string> UbxMonitor::input(const uint8_t *data, size_t size,
                                           double now) {
  std::vector<std::string> lines;
  buffer_.insert(buffer_.end(), data, data + size);
  size_t at = 0;
  while (buffer_.size() - at >= kHeader + kChecksum) {
    if (buffer_[at] != kSync1 || buffer_[at + 1] != kSync2) {
      ++at;
      continue;
    }
    size_t length = buffer_[at + 4] | buffer_[at + 5] << 8;
    if (length > kMaxPayload) {
      ++at;
      continue;
    }
    if (buffer_.size() - at < kHeader + length + kChecksum)
      break;
    uint8_t a = 0, b = 0;
    for (size_t i = at + 2; i < at + kHeader + length; ++i) {
      a += buffer_[i];
      b += a;
    }
    if (a != buffer_[at + kHeader + length] ||
        b != buffer_[at + kHeader + length + 1]) {
      ++at;
      continue;
    }
    std::vector<uint8_t> payload(buffer_.begin() + at + kHeader,
                                 buffer_.begin() + at + kHeader + length);
    frame(buffer_[at + 2], buffer_[at + 3], payload, lines);
    at += kHeader + length + kChecksum;
  }
  buffer_.erase(buffer_.begin(), buffer_.begin() + at);
  // text and other messages in between must not pile up
  if (buffer_.size() > kHeader + kMaxPayload + kChecksum)
    buffer_.clear();

  if (summarised_ < 0)
    summarised_ = now;
  if (now - summarised_ >= kInterval) {
    summarised_ = now;
    if (!counts_.empty())
      lines.push_back("receiver took in the last " + format("%.0f", kInterval) +
                      " s: " + summary());
    else
      lines.push_back("receiver took no correction messages in the last " +
                      format("%.0f", kInterval) + " s");
    lines.push_back(
        "receiver signals: " +
        (signals_.empty() ? std::string("no UBX-NAV-SIG yet") : signals_));
    lines.insert(lines.end(), residuals_.begin(), residuals_.end());
    if (comms_.known) {
      lines.push_back(format(
          "receiver USB port: %u SPARTN messages parsed (%u in the last "
          "%.0f s), %u bytes skipped (%u more), %u bytes received, %u "
          "overruns",
          comms_.spartn, comms_.spartn - comms_.reportedSpartn, kInterval,
          comms_.skipped, comms_.skipped - comms_.reportedSkipped, comms_.bytes,
          comms_.overruns));
      comms_.reportedSpartn = comms_.spartn;
      comms_.reportedSkipped = comms_.skipped;
    }
    counts_.clear();
  }
  return lines;
}

} // namespace receiver
