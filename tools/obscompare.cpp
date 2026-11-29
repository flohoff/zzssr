/// \file
/// Run the converter on a recording and compare its observations with the RTCM
/// output of the reference converter for the same recording (tools/refrun).
///
/// usage: obscompare recording ref.rtcm datumfile antex
///                   [-s seconds] [-d seconds] [-o our.rtcm]
///
/// -s leaves out the first seconds of output, while the two programs may still
/// use corrections of different age after starting up.
/// -d delays the switch to new corrections to that age; 6 mimics the reference.
///
/// Our output is written only where -o says, and never over an existing file
/// that does not look like RTCM: the other arguments are precious inputs.
///
/// A rover's RTK solution works with differences between satellites
/// ("single differences" here, the rover provides the second difference), so
/// both streams are compared after removing, per epoch, system and signal, the
/// difference of a reference satellite. For the carrier phase whole cycles are
/// removed too, as they are part of the unknown ambiguities.

#include "convert/converter.hpp"
#include "ssrz/frame.hpp"

#include "rtklib.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace {

struct Value {
  double code, phase; ///< [m], [cycles]
  bool slip;
};
/// (time of week in ms, satellite number, RINEX code) -> observation
using Key = std::tuple<long, int, int>;

struct Stream {
  std::map<Key, Value> obs;
  gnss::Vec3 station{};
  bool hasStation = false;
};

/// \param channels  GLONASS channels (+8, 0 unknown) by slot; MSM4 does not
///                  carry them
Stream decode(const std::vector<uint8_t> &data, const gtime_t &near,
              const std::vector<int> &channels) {
  static rtcm_t r;
  init_rtcm(&r);
  r.time = near;
  for (size_t i = 0; i < channels.size() && i < MAXPRNGLO; ++i)
    r.nav.glo_fcn[i] = channels[i];
  Stream s;
  auto collect = [&] {
    for (int i = 0; i < r.obs.n; ++i) {
      const obsd_t &o = r.obs.data[i];
      int week;
      long tow = std::lround(time2gpst(o.time, &week) * 1000);
      for (int k = 0; k < NFREQ + NEXOBS; ++k)
        if (o.code[k] && o.P[k] != 0)
          s.obs[{tow, o.sat, o.code[k]}] = {o.P[k], o.L[k],
                                            (o.LLI[k] & 1) != 0};
    }
    r.obs.n = 0;
  };
  for (uint8_t byte : data) {
    int result = input_rtcm3(&r, byte);
    if (result == 1)
      collect();
    if (result == 5) {
      for (int i = 0; i < 3; ++i)
        s.station[i] = r.sta.pos[i];
      s.hasStation = true;
    }
  }
  collect();
  free_rtcm(&r);
  return s;
}

struct Statistics {
  std::vector<double> v;
  void add(double x) { v.push_back(x); }
  void print(const char *name) const {
    if (v.empty()) {
      std::printf("%-28s no values\n", name);
      return;
    }
    double sum = 0, sum2 = 0;
    std::vector<double> a;
    for (double x : v) {
      sum += x;
      sum2 += x * x;
      a.push_back(std::fabs(x));
    }
    std::sort(a.begin(), a.end());
    auto at = [&](double q) {
      return a[static_cast<size_t>(q * (a.size() - 1))];
    };
    std::printf("%-28s n %7zu mean %+8.4f rms %7.4f  50%% %7.4f 95%% %7.4f "
                "99%% %7.4f max %7.4f\n",
                name, v.size(), sum / v.size(), std::sqrt(sum2 / v.size()),
                at(0.5), at(0.95), at(0.99), a.back());
  }
};

} // namespace

int main(int argc, char **argv) {
  const char *output = nullptr;
  double skip = 0, delay = 0;
  bool usage = argc < 5;
  for (int i = 5; i < argc && !usage; i += 2) {
    if (i + 1 < argc && std::string(argv[i]) == "-o")
      output = argv[i + 1];
    else if (i + 1 < argc && std::string(argv[i]) == "-s")
      skip = std::atof(argv[i + 1]);
    else if (i + 1 < argc && std::string(argv[i]) == "-d")
      delay = std::atof(argv[i + 1]);
    else
      usage = true;
  }
  if (usage) {
    std::fprintf(stderr, "usage: obscompare recording ref.rtcm datumfile "
                         "antex [-s seconds] [-d seconds] [-o our.rtcm]\n");
    return 2;
  }
  if (output) {
    std::ifstream existing(output, std::ios::binary);
    int c = existing ? existing.get() : EOF;
    if (c != EOF && c != 0xD3) {
      std::fprintf(stderr, "refusing to overwrite %s: not an RTCM file\n",
                   output);
      return 2;
    }
  }
  std::ifstream datumFile(argv[3]);
  std::ifstream recording(argv[1], std::ios::binary);
  std::ifstream theirsFile(argv[2], std::ios::binary);
  if (!datumFile || !recording || !theirsFile) {
    std::fprintf(stderr, "cannot open input\n");
    return 1;
  }
  auto datum = convert::findDatum(convert::parseDatumFile(datumFile),
                                  "ETRF_R2025", "ITRF20");
  if (!datum) {
    std::fprintf(stderr, "datum transformation not defined\n");
    return 1;
  }

  // --- run the converter with the timing of the recording ------------------
  std::ifstream antex(argv[4]);
  osr::SatelliteAntennas antennas;
  antennas.read(antex);
  convert::ConverterOptions options;
  options.observation.antennas = &antennas;
  options.observation.minAge = delay;
  convert::Converter converter(*datum, options);
  ssrz::FrameParser frames;
  io::LineSplitter lines;
  std::vector<uint8_t> ours, payload;
  std::vector<std::pair<double, io::GgaFix>> due; // computed 0.8 s later
  gnss::GpsTime first;
  size_t epochs = 0;
  auto run = [&](double now) {
    while (!due.empty() && due.front().first <= now) {
      if (auto e = converter.rover(due.front().second)) {
        if (!epochs++)
          first = e->time;
        ours.insert(ours.end(), e->rtcm.begin(), e->rtcm.end());
      }
      due.erase(due.begin());
    }
  };
  for (std::string head; std::getline(recording, head);) {
    double stamp;
    char name[32];
    size_t length;
    if (std::sscanf(head.c_str(), "%lf %31s %zu", &stamp, name, &length) != 3)
      break;
    std::vector<char> data(length);
    if (!recording.read(data.data(), length))
      break;
    run(stamp);
    if (std::string(name) == "dab") {
      frames.feed(reinterpret_cast<uint8_t *>(data.data()), length);
      while (frames.next(payload))
        converter.input(payload);
    } else if (std::string(name) == "rover") {
      for (const auto &line : lines.feed(data.data(), length))
        if (auto fix = io::parseGga(line))
          if (std::fmod(fix->timeOfDay, 1.0) == 0 &&
              (due.empty() || due.back().second.timeOfDay != fix->timeOfDay))
            due.emplace_back(stamp + 0.8, *fix);
    }
  }
  if (output)
    std::ofstream(output, std::ios::binary)
        .write(reinterpret_cast<const char *>(ours.data()), ours.size());
  if (!epochs) {
    std::fprintf(stderr, "no epochs\n");
    return 1;
  }

  // --- compare --------------------------------------------------------------
  gtime_t near = gpst2time(first.week(), first.tow());
  std::vector<int> channels(MAXPRNGLO, 0);
  for (int slot = 1; slot <= MAXPRNGLO; ++slot)
    if (const auto *e = converter.ephemerides().latest({ssrz::GLO, slot}))
      channels[slot - 1] = e->channel() + 8;
  Stream a = decode(ours, near, channels);
  std::vector<uint8_t> reference((std::istreambuf_iterator<char>(theirsFile)),
                                 {});
  Stream b = decode(reference, near, channels);
  if (a.hasStation && b.hasStation) {
    gnss::Vec3 d = gnss::operator-(a.station, b.station);
    std::printf("station difference %.4f m\n", gnss::norm(d));
  }

  // group the common observations by epoch, system and signal
  struct Pair {
    int sat;
    Value ours, theirs;
  };
  std::map<std::tuple<long, int, int>, std::vector<Pair>> groups;
  std::map<long, size_t> ourEpochs, theirEpochs;
  size_t onlyOurs = 0, common = 0;
  for (const auto &[key, v] : a.obs) {
    auto [tow, sat, code] = key;
    if (tow < first.tow() * 1000 + skip * 1000)
      continue;
    ourEpochs[tow]++;
    auto other = b.obs.find(key);
    if (other == b.obs.end()) {
      ++onlyOurs;
      continue;
    }
    ++common;
    groups[{tow, satsys(sat, nullptr), code}].push_back(
        {sat, v, other->second});
  }
  size_t onlyTheirs = 0;
  for (const auto &[key, v] : b.obs) {
    int sys = satsys(std::get<1>(key), nullptr);
    if ((sys & (SYS_GPS | SYS_GLO | SYS_GAL | SYS_CMP)) &&
        ourEpochs.count(std::get<0>(key)) && !a.obs.count(key))
      ++onlyTheirs;
  }
  std::printf("epochs ours %zu; observations common %zu, only ours %zu, only "
              "reference %zu\n",
              ourEpochs.size(), common, onlyOurs, onlyTheirs);

  // One reference satellite per system, the same for as long as possible.
  std::map<std::string, Statistics> stats;
  std::map<int, int> referenceSat;
  std::map<std::pair<int, int>, std::pair<long, double>> previous;
  Statistics jumps;
  for (const auto &[key, list] : groups) {
    auto [tow, sys, code] = key;
    if (list.size() < 2)
      continue;
    const Pair *ref = nullptr;
    for (const Pair &p : list)
      if (p.sat == referenceSat[sys])
        ref = &p;
    if (!ref) {
      // the satellite with the most epochs in common serves best: take the
      // one with the smallest code difference to the group median
      std::vector<double> d;
      for (const Pair &p : list)
        d.push_back(p.ours.code - p.theirs.code);
      std::sort(d.begin(), d.end());
      double median = d[d.size() / 2];
      for (const Pair &p : list)
        if (!ref || std::fabs(p.ours.code - p.theirs.code - median) <
                        std::fabs(ref->ours.code - ref->theirs.code - median))
          ref = &p;
      referenceSat[sys] = ref->sat;
    }
    const char *system = sys == SYS_GPS   ? "GPS "
                         : sys == SYS_GLO ? "GLO "
                         : sys == SYS_GAL ? "GAL "
                                          : "BDS ";
    std::string name =
        std::string(system) + code2obs(static_cast<uint8_t>(code));
    // GLONASS satellites differ in wavelength
    auto wavelength = [&](int sat) {
      int slot = 0;
      int fcn = satsys(sat, &slot) == SYS_GLO ? channels[slot - 1] - 8 : 0;
      return CLIGHT / code2freq(sys, static_cast<uint8_t>(code), fcn);
    };
    for (const Pair &p : list) {
      if (&p == ref)
        continue;
      double dc =
          (p.ours.code - p.theirs.code) - (ref->ours.code - ref->theirs.code);
      stats[name + " code [m]"].add(dc);
      if (p.ours.phase == 0 || p.theirs.phase == 0 || ref->ours.phase == 0 ||
          ref->theirs.phase == 0)
        continue;
      // Remove the whole cycles of each satellite, then difference in metres.
      // Both programs model the same ranges, so there is no common offset.
      auto fraction = [&](const Pair &q) {
        double cycles = q.ours.phase - q.theirs.phase;
        return (cycles - std::round(cycles)) * wavelength(q.sat);
      };
      double difference = fraction(p) - fraction(*ref);
      stats[name + " phase [m]"].add(difference);
      // continuity: change of the difference from one epoch to the next
      auto k = std::make_pair(p.sat * 1000 + code, ref->sat);
      auto before = previous.find(k);
      if (before != previous.end() && tow - before->second.first == 1000)
        jumps.add(difference - before->second.second);
      previous[k] = {tow, difference};
    }
  }
  for (const auto &[name, s] : stats)
    s.print(name.c_str());
  jumps.print("phase change per epoch [m]");
  return 0;
}
