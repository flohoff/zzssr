/// \file
/// Compare our satellite components with the per satellite values that the
/// reference converter prints with debug bit 4096 ("SSI" lines).
///
/// usage: ssicompare stream.rtcm ref.log [X Y Z]
///
/// stream.rtcm is the stream the reference processed. X Y Z is the ECEF
/// position the logged ranges refer to; without it the position is solved from
/// the log's satellite positions and ranges. (It equals the station coordinates
/// that the reference sends in RTCM 1006, i.e. it is given in the output datum,
/// while the observations themselves are computed for the position in the datum
/// of the corrections.)
///
/// The comparison separates models from timing: the reference switches to new
/// corrections only some seconds after their time tag, so for every line the
/// correction set is identified by its clock values, and all other columns are
/// then computed from that set and compared. How old the chosen sets were is
/// reported separately.

#include "eph/ephemeris_store.hpp"
#include "osr/atmosphere.hpp"
#include "osr/correction_store.hpp"
#include "osr/ionosphere.hpp"
#include "osr/satellite.hpp"
#include "osr/site.hpp"
#include "ssrz/frame.hpp"
#include "ssrz/signals.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

namespace {

struct Column {
  explicit Column(double limit) : limit(limit) {}
  double limit; ///< largest accepted difference
  size_t count = 0, beyond = 0;
  double max = 0, sum2 = 0;
  std::string worst;
  void add(double difference, const std::string &where) {
    ++count;
    beyond += std::fabs(difference) > limit;
    sum2 += difference * difference;
    if (std::fabs(difference) > max || count == 1) {
      max = std::fabs(difference);
      worst = where;
    }
  }
};

std::vector<std::string> split(const std::string &line) {
  std::vector<std::string> fields;
  std::stringstream in(line);
  for (std::string f; std::getline(in, f, ',');) {
    size_t a = f.find_first_not_of(" \t"), b = f.find_last_not_of(" \t");
    fields.push_back(a == std::string::npos ? "" : f.substr(a, b - a + 1));
  }
  return fields;
}

/// Least squares position from satellite positions and geometric ranges.
std::optional<osr::Vec3> solve(const std::vector<std::string> &lines) {
  std::vector<std::pair<osr::Vec3, double>> obs;
  for (const auto &line : lines) {
    auto f = split(line);
    if (f.size() >= 45 && f[1] != "week")
      obs.push_back({{std::atof(f[9].c_str()), std::atof(f[10].c_str()),
                      std::atof(f[11].c_str())},
                     std::atof(f[8].c_str())});
  }
  if (obs.size() < 4)
    return std::nullopt;
  osr::Vec3 p{4e6, 6e5, 4.9e6}; // anywhere in central Europe will converge
  for (int iteration = 0; iteration < 10; ++iteration) {
    double n[3][4] = {}; // normal equations with right hand side
    for (const auto &[satellite, range] : obs) {
      double residual = range - osr::geometricRange(satellite, p);
      double j[3];
      for (int i = 0; i < 3; ++i) {
        osr::Vec3 q = p;
        q[i] += 1;
        j[i] = osr::geometricRange(satellite, q) -
               osr::geometricRange(satellite, p);
      }
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c)
          n[r][c] += j[r] * j[c];
        n[r][3] += j[r] * residual;
      }
    }
    for (int i = 0; i < 3; ++i)
      for (int r = 0; r < 3; ++r) {
        if (r == i)
          continue;
        double factor = n[r][i] / n[i][i];
        for (int c = 0; c < 4; ++c)
          n[r][c] -= factor * n[i][c];
      }
    for (int i = 0; i < 3; ++i)
      p[i] += n[i][3] / n[i][i];
  }
  return p;
}

} // namespace

int main(int argc, char **argv) {
  if (argc != 3 && argc != 6) {
    std::fprintf(stderr, "usage: ssicompare stream.rtcm ref.log [X Y Z]\n");
    return 2;
  }

  // --- the whole stream first ----------------------------------------------
  std::ifstream stream(argv[1], std::ios::binary);
  if (!stream) {
    std::perror(argv[1]);
    return 1;
  }
  ssrz::FrameParser parser;
  ssrz::Decoder decoder;
  eph::EphemerisStore ephemerides;
  // the whole recording is read before comparing: keep everything
  osr::CorrectionStore corrections(1e9);
  std::vector<std::vector<uint8_t>> waiting; // ephemerides before the time
  std::vector<uint8_t> payload;
  char buffer[4096];
  while (stream.read(buffer, sizeof buffer) || stream.gcount()) {
    parser.feed(reinterpret_cast<uint8_t *>(buffer), stream.gcount());
    while (parser.next(payload)) {
      if (ssrz::messageNumber(payload)) {
        ssrz::Result r = decoder.decode(payload);
        if (r.status == ssrz::Result::OK)
          corrections.add(r.message, decoder.metadata(),
                          [&](int id) { return decoder.grid(id); });
      } else {
        waiting.push_back(payload);
      }
      if (corrections.reference()) {
        for (const auto &p : waiting)
          ephemerides.add(p, *corrections.reference());
        waiting.clear();
      }
    }
  }

  // --- then the reference values -------------------------------------------
  std::ifstream log(argv[2], std::ios::binary);
  if (!log) {
    std::perror(argv[2]);
    return 1;
  }
  std::string text((std::istreambuf_iterator<char>(log)), {});
  std::replace(text.begin(), text.end(), '\r', '\n');

  // The limits reflect the number of digits printed by the reference.
  std::map<std::string, Column> columns{
      {"01 wavelength [m]", Column{1e-8}},
      {"02 azimuth [deg]", Column{1e-6}},
      {"03 elevation [deg]", Column{1e-6}},
      {"04 range [m]", Column{1e-3}},
      {"05 position [m]", Column{1e-3}},
      {"06 low rate clock [m]", Column{1e-4}},
      {"07 high rate clock [m]", Column{1e-4}},
      {"08 orbit [m]", Column{1e-4}},
      {"09 code bias [m]", Column{1e-4}},
      {"10 phase bias, fraction [m]", Column{1e-4}},
      {"11 shapiro [m]", Column{1e-4}},
      // Atmosphere. The gridded ionosphere, the dry mapping function and the
      // tide agree closely but not to the last printed digit.
      {"12 iono global [TECU]", Column{1e-5}},
      {"13 iono regional [TECU]", Column{1e-5}},
      {"14 iono gridded [TECU]", Column{3e-3}},
      {"15 iono total [TECU]", Column{3e-3}},
      {"16 iono total [m]", Column{8e-4}},
      {"17 zenith dry [m]", Column{1e-4}},
      {"18 zenith wet [m]", Column{1e-4}},
      {"19 slant dry [m]", Column{5e-4}},
      {"20 slant wet [m]", Column{3e-4}},
      {"21 tropo regional [m]", Column{1e-4}},
      {"22 tropo gridded [m]", Column{1e-4}},
      {"23 tropo total [m]", Column{1e-3}},
      {"24 wind-up [cycles]", Column{1e-3}},
      {"25 solid tide [m]", Column{2e-3}},
  };
  size_t lines = 0, noCorrection = 0, noEphemeris = 0, noModel = 0;
  std::map<int, size_t> lowAge, highAge;
  std::map<std::string, std::set<long>> cycleOffsets;
  std::set<std::string> seen;

  std::vector<std::string> ssi; // the "SSI,..." parts of all lines
  std::stringstream in(text);
  for (std::string line; std::getline(in, line);) {
    size_t start = line.find("SSI,");
    if (start != std::string::npos)
      ssi.push_back(line.substr(start));
  }
  osr::Vec3 receiver;
  if (argc == 6) {
    receiver = {std::atof(argv[3]), std::atof(argv[4]), std::atof(argv[5])};
  } else if (auto p = solve(ssi)) {
    receiver = *p;
  } else {
    std::fprintf(stderr, "too few SSI lines to solve for the position\n");
    return 1;
  }
  std::printf("reference position %.4f %.4f %.4f\n", receiver[0], receiver[1],
              receiver[2]);

  for (const std::string &line : ssi) {
    auto f = split(line);
    if (f.size() < 45 || f[1] == "week" || f[3].size() != 3)
      continue;
    int sys = f[3][0] == 'G'   ? ssrz::GPS
              : f[3][0] == 'R' ? ssrz::GLO
              : f[3][0] == 'E' ? ssrz::GAL
              : f[3][0] == 'C' ? ssrz::BDS
                               : -1;
    if (sys < 0)
      continue;
    ssrz::SatId sat{sys, std::atoi(f[3].c_str() + 1)};
    int signal = ssrz::signalBit(sys, f[4]);
    auto t = gnss::GpsTime::fromWeekTow(std::atoi(f[1].c_str()),
                                        std::atof(f[2].c_str()));
    auto value = [&](int i) { return std::atof(f[i].c_str()); };
    std::string where = f[3] + " " + f[4] + " " + f[2];
    if (!seen.insert(where).second)
      continue;
    ++lines;

    // Identify the sets: newest first, low rate clock must agree, then a high
    // rate value of that set, or none if the reference shows zero.
    const osr::LowRateEntry *low = nullptr;
    const osr::HighRateEntry *high = nullptr;
    double bestOrbit = 1e9;
    std::optional<osr::SatelliteState> state;
    const auto &lows = corrections.lowRates(sat);
    for (auto l = lows.rbegin(); l != lows.rend(); ++l) {
      if (t < l->time || t.since(l->time) > 120 || l->data.clock.empty() ||
          std::fabs(-l->data.clock[0] - value(12)) > 1e-4)
        continue;
      const osr::HighRateEntry *match = nullptr;
      const auto &highs = corrections.highRates(sat);
      for (auto h = highs.rbegin(); h != highs.rend() && !match; ++h) {
        double offset = h->time.since(l->time);
        if (h->time <= t && offset >= 0 && offset < l->interval &&
            !h->data.clock.empty() &&
            std::fabs(-h->data.clock[0] - value(13)) < 5e-5)
          match = &*h;
      }
      if (!match && std::fabs(value(13)) > 5e-5)
        continue;
      const eph::Ephemeris *e = ephemerides.find(sat, l->data.iod, l->iodBits);
      if (!e)
        continue;
      auto s = osr::satelliteState(*e, *l, match, t, receiver);
      // sets with equal clocks are told apart by their orbit correction
      if (s && std::fabs(s->orbit - value(14)) < bestOrbit) {
        bestOrbit = std::fabs(s->orbit - value(14));
        low = &*l;
        high = match;
        state = s;
      }
    }
    if (!state) {
      if (lows.empty())
        ++noCorrection;
      else if (!ephemerides.count(sat))
        ++noEphemeris;
      else
        ++noModel;
      continue;
    }
    ++lowAge[static_cast<int>(t.since(low->time))];
    if (high)
      ++highAge[static_cast<int>(t.since(high->time))];

    auto add = [&](const char *name, double difference) {
      columns.at(name).add(difference, where);
    };
    const eph::Ephemeris &e =
        *ephemerides.find(sat, low->data.iod, low->iodBits);
    double frequency = ssrz::carrierFrequency(sys, signal, e.channel());
    double wavelength = osr::kSpeedOfLight / frequency;
    add("01 wavelength [m]", wavelength - value(5));
    add("02 azimuth [deg]",
        std::remainder(state->azimuth * 180 / M_PI - value(6), 360));
    add("03 elevation [deg]", state->elevation * 180 / M_PI - value(7));
    // the reference lists position and range *without* the orbit correction,
    // whose effect has a column of its own
    add("04 range [m]", state->range - state->orbit - value(8));
    add("05 position [m]",
        std::hypot(std::hypot(state->broadcast[0] - value(9),
                              state->broadcast[1] - value(10)),
                   state->broadcast[2] - value(11)));
    add("06 low rate clock [m]", state->lowRateClock - value(12));
    add("07 high rate clock [m]", state->highRateClock - value(13));
    add("08 orbit [m]", state->orbit - value(14));
    auto code = osr::codeBias(*low, signal);
    if (code && !f[15].empty())
      add("09 code bias [m]", *code - value(15));
    if (auto phase = osr::phaseBias(*low, signal, e.channel());
        phase && !f[16].empty()) {
      double cycles = (phase->metres - value(16)) / wavelength;
      add("10 phase bias, fraction [m]",
          (cycles - std::round(cycles)) * wavelength);
      cycleOffsets[f[3] + " " + f[4]].insert(std::lround(cycles));
    }
    add("11 shapiro [m]", state->shapiro - value(32));

    const osr::AtmosphereSet *set = corrections.atmosphere(low->time);
    osr::Ionosphere iono;
    if (set)
      iono = osr::ionosphere(*set, *state, e, *low, receiver, t);
    add("12 iono global [TECU]", iono.global.value_or(0) - value(19));
    add("13 iono regional [TECU]", iono.regional.value_or(0) - value(21));
    add("14 iono gridded [TECU]", iono.gridded.value_or(0) - value(22));
    add("15 iono total [TECU]", iono.total() - value(18));
    add("16 iono total [m]",
        osr::ionosphereMetres(iono.total(), frequency) - value(17));
    osr::Troposphere trop = osr::troposphere(set, *state, receiver, t);
    add("17 zenith dry [m]", trop.zenith.dry - value(27));
    add("18 zenith wet [m]", trop.zenith.wet - value(28));
    add("19 slant dry [m]", trop.slantDry - value(29));
    add("20 slant wet [m]", trop.slantWet - value(30));
    add("21 tropo regional [m]", trop.regional - value(25));
    add("22 tropo gridded [m]", trop.gridded - value(26));
    add("23 tropo total [m]", trop.total() - value(23));
    // whole cycles are arbitrary
    double windup =
        osr::phaseWindup(state->broadcast, state->velocity, receiver) -
        value(31);
    add("24 wind-up [cycles]", windup - std::round(windup));
    osr::Vec3 tide = osr::solidEarthTide(receiver, t);
    add("25 solid tide [m]",
        std::hypot(std::hypot(tide[0] - value(36), tide[1] - value(37)),
                   tide[2] - value(38)));
  }

  std::printf("%zu satellite lines; skipped: %zu no correction, %zu no "
              "ephemeris, %zu no matching set\n",
              lines, noCorrection, noEphemeris, noModel);
  bool pass = true;
  std::printf("%-30s %7s %12s %12s %7s\n", "column", "values", "max diff",
              "rms", "beyond");
  for (const auto &[name, c] : columns) {
    bool ok = c.count && c.max <= c.limit;
    pass &= ok;
    std::printf("%-30s %7zu %12.3g %12.3g %7zu  %s %s\n", name.c_str() + 3,
                c.count, c.max, c.count ? std::sqrt(c.sum2 / c.count) : 0.0,
                c.beyond, ok ? "ok" : "DIFF", ok ? "" : c.worst.c_str());
  }
  // The absolute number of whole cycles is arbitrary (it is absorbed by the
  // ambiguity), but it must not change for a satellite and signal.
  size_t jumps = 0, offset = 0;
  for (const auto &[key, values] : cycleOffsets) {
    jumps += values.size() > 1;
    offset += values.size() == 1 && *values.begin() != 0;
  }
  std::printf("phase bias whole cycles: %zu signals, %zu with a constant "
              "non zero offset, %zu changing\n",
              cycleOffsets.size(), offset, jumps);
  for (auto *ages : {&lowAge, &highAge}) {
    std::printf("%s age [s]:", ages == &lowAge ? "low rate" : "high rate");
    for (auto [age, n] : *ages)
      std::printf(" %d:%zu", age, n);
    std::printf("\n");
  }
  return pass && !jumps ? 0 : 1;
}
