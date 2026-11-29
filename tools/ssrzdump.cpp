/// \file
/// Inspect an RTCM3 file containing SSRZ.
///
/// Without options a summary per message type is printed: how many messages
/// there are and how many of them decode. With -v every decoded value is
/// printed, one record per line, in a form that is easy to compare by script:
///
///     ZM<nnn> t=<time tag> [satellite or grid] key=value,value,...

#include "ssrz/decoder.hpp"
#include "ssrz/frame.hpp"
#include "ssrz/signals.hpp"

#include <cstdio>
#include <cstring>
#include <map>

namespace {

using namespace ssrz;

/// Print values as a comma separated list, "nan" marking invalid ones.
void list(const std::vector<double> &v) {
  for (size_t i = 0; i < v.size(); ++i)
    std::printf("%s%.10g", i ? "," : "", v[i]);
}

/// Prints one decoded message; one overload per message type.
struct Printer {
  const Decoder &decoder;

  void operator()(const HighRate &m) const {
    for (const auto &s : m.sats) {
      std::printf("ZM001 t=%d %s clock=", m.time, satName(s.sat).c_str());
      list(s.clock);
      std::printf(" orbit=");
      list(s.orbit);
      std::printf("\n");
    }
  }
  void operator()(const LowRate &m) const {
    for (const auto &s : m.sats) {
      std::printf("ZM002 t=%d %s iod=%d clock=", m.time, satName(s.sat).c_str(),
                  s.iod);
      list(s.clock);
      std::printf(" orbit=");
      list(s.orbit);
      std::printf(" velocity=");
      list(s.velocity);
      for (const auto &b : s.code)
        std::printf(" cb.%s=%.10g", signalName(s.sat.sys, b.signal).c_str(),
                    b.value);
      for (const auto &b : s.phase)
        std::printf(" pb.%s=%.10g,%d", signalName(s.sat.sys, b.signal).c_str(),
                    b.value, b.discontinuity);
      std::printf("\n");
    }
  }
  void operator()(const GridIono &m) const {
    for (const auto &s : m.sats) {
      std::printf("ZM003 t=%d grid=%d iod=%d %s tecu=", m.time, m.gridId,
                  m.gridIod, satName(s.sat).c_str());
      list(s.values);
      std::printf("\n");
    }
  }
  void operator()(const GridTropo &m) const {
    for (const auto &[component, values] : m.components) {
      std::printf("ZM004 t=%d grid=%d iod=%d comp=%d scale=", m.time, m.gridId,
                  m.gridIod, component);
      list(values);
      std::printf("\n");
    }
  }
  void operator()(const RegIono &m) const {
    for (const auto &s : m.sats) {
      std::printf("ZM005 t=%d %s coef=", m.time, satName(s.sat).c_str());
      list(s.values);
      std::printf("\n");
    }
  }
  void operator()(const Vtec &m) const {
    std::printf("ZM006 t=%d coef=", m.time);
    list(m.coef);
    std::printf("\n");
  }
  void operator()(const RegTropo &m) const {
    for (const auto &r : m.regions) {
      for (int c = DRY; c <= TOTAL; ++c) {
        if (r.coef[c].empty())
          continue;
        std::printf("ZM007 t=%d region=%d comp=%d coef=", m.time, r.id, c);
        list(r.coef[c]);
        std::printf("\n");
      }
      if (!r.mapping.empty()) {
        std::printf("ZM007 t=%d region=%d comp=%d coef=", m.time, r.id,
                    MAPPING);
        list(r.mapping);
        std::printf("\n");
      }
    }
  }
  void operator()(const TimeTag &m) const {
    std::printf("ZM009 type=%d week=%d seconds=%d\n", m.type, m.week,
                m.seconds);
  }
  void operator()(const StreamId &m) const {
    std::printf("ZM010 version=%d provider=%d stream=%d\n", m.version,
                m.provider, m.stream);
  }
  void operator()(const LeapSecond &m) const {
    std::printf("ZM024 year=%d month=%d current=%d change=%d\n", m.year,
                m.month, m.current, m.change.value_or(0));
  }
  void operator()(const GridUpdate &m) const {
    for (int id : m.ids) {
      const Grid &g = *decoder.grid(id);
      int point = 0;
      for (size_t c = 0; c < g.chains.size(); ++c)
        for (const auto &p : g.chains[c].points)
          std::printf("ZM013 grid=%d iod=%d chain=%zu point=%d "
                      "llh=%.10f,%.10f,%.1f\n",
                      g.id, g.iod, c, point++, p.lat, p.lon, p.height);
    }
  }
  // metadata updates have no values of their own
  void operator()(const GroupsUpdate &) const {}
  void operator()(const MetadataUpdate &) const {}
  void operator()(const std::monostate &) const {}
};

struct Stats {
  size_t messages = 0, bytes = 0, ok = 0, pending = 0, errors = 0;
  std::string lastError;
};

} // namespace

int main(int argc, char **argv) {
  bool verbose = argc == 3 && std::strcmp(argv[1], "-v") == 0;
  if (argc != 2 && !verbose) {
    std::fprintf(stderr, "usage: ssrzdump [-v] file\n");
    return 2;
  }
  const char *path = argv[argc - 1];
  FILE *f = std::fopen(path, "rb");
  if (!f) {
    std::perror(path);
    return 1;
  }

  FrameParser parser;
  Decoder decoder;
  std::vector<uint8_t> payload;
  // key: SSRZ message number, or -(RTCM message type) for anything else
  std::map<int, Stats> stats;
  uint8_t buf[4096];
  for (bool eof = false; !eof;) {
    size_t n = std::fread(buf, 1, sizeof buf, f);
    eof = n == 0;
    parser.feed(buf, n);
    while (parser.next(payload, eof)) {
      int key = messageNumber(payload);
      if (!key && payload.size() >= 2)
        key = -(payload[0] << 4 | payload[1] >> 4);
      Stats &s = stats[key];
      ++s.messages;
      s.bytes += payload.size();
      if (key <= 0)
        continue;

      Result r = decoder.decode(payload);
      if (r.status == Result::OK) {
        ++s.ok;
        if (verbose)
          std::visit(Printer{decoder}, r.message);
      } else if (r.status == Result::PENDING) {
        ++s.pending;
      } else {
        ++s.errors;
        s.lastError = r.error;
      }
    }
  }
  std::fclose(f);

  // in verbose mode the summary goes to stderr to keep stdout parseable
  FILE *out = verbose ? stderr : stdout;
  for (const auto &[number, s] : stats) {
    if (number > 0)
      std::fprintf(out, "ZM%03d    ", number);
    else
      std::fprintf(out, "RTCM %4d", -number);
    std::fprintf(out, " %8zu msgs %10zu bytes", s.messages, s.bytes);
    if (number > 0)
      std::fprintf(out, "  ok %zu pending %zu error %zu %s", s.ok, s.pending,
                   s.errors, s.lastError.c_str());
    std::fprintf(out, "\n");
  }
  std::fprintf(out, "bad crc %zu, skipped %zu bytes\n", parser.badCrc(),
               parser.skipped());
}
