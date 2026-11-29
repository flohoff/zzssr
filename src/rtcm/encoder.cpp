#include "rtcm/encoder.hpp"
#include "ssrz/signals.hpp"

#include "rtklib.h"

#include <cmath>
#include <cstring>
#include <new>
#include <string>

namespace rtcm {

namespace {
/// Signal strength announced for all signals [dB-Hz]; a synthetic observation
/// has none, but receivers expect a plausible value.
constexpr double kSignalStrength = 42;
/// The antenna descriptor that tells a rover to apply no antenna corrections.
constexpr const char *kAntenna = "GPPNULLANTENNA";
constexpr const char *kReceiver = "ZZSSR";
} // namespace

struct Encoder::State {
  rtcm_t rtcm;
  State() {
    if (!init_rtcm(&rtcm))
      throw std::bad_alloc();
  }
  ~State() { free_rtcm(&rtcm); }
};

Encoder::Encoder(int stationId) : state_(std::make_unique<State>()) {
  rtcm_t &r = state_->rtcm;
  r.staid = stationId;
  std::strcpy(r.sta.antdes, kAntenna);
  std::strcpy(r.sta.rectype, kReceiver);
}

Encoder::~Encoder() = default;

std::vector<uint8_t> Encoder::encode(
    const gnss::GpsTime &t, const gnss::Vec3 &station,
    const std::vector<convert::SatelliteObservation> &observations) {
  rtcm_t &r = state_->rtcm;
  r.time = gpst2time(t.week(), t.tow());
  for (int i = 0; i < 3; ++i)
    r.sta.pos[i] = station[i];

  // hand the observations to RTKLIB
  int n = 0;
  bool gps = false, galileo = false;
  for (const auto &sat : observations) {
    int sys = sat.sat.sys == ssrz::GPS   ? SYS_GPS
              : sat.sat.sys == ssrz::GAL ? SYS_GAL
                                         : 0;
    int number = sys ? satno(sys, sat.sat.id) : 0;
    if (!number || n >= MAXOBS)
      continue;
    obsd_t &o = r.obs.data[n];
    o = {};
    o.time = r.time;
    o.sat = static_cast<uint8_t>(number);
    bool used = false;
    for (const auto &s : sat.signals) {
      std::string name = ssrz::signalName(sat.sat.sys, s.signal);
      uint8_t code = obs2code(name.c_str());
      int slot = code ? code2idx(sys, code) : -1;
      if (slot < 0 || slot >= NFREQ || o.code[slot])
        continue;
      o.code[slot] = code;
      o.P[slot] = s.code;
      o.L[slot] = s.phase.value_or(0);
      o.LLI[slot] = s.phase && s.slip ? 1 : 0;
      o.SNR[slot] = static_cast<uint16_t>(kSignalStrength / SNR_UNIT + 0.5);
      used = true;
    }
    if (used) {
      ++n;
      (sys == SYS_GPS ? gps : galileo) = true;
    }
  }
  r.obs.n = n;

  std::vector<uint8_t> out;
  auto emit = [&](int type, bool more) {
    if (gen_rtcm3(&r, type, 0, more))
      out.insert(out.end(), r.buff, r.buff + r.nbyte);
  };
  emit(1006, false);
  emit(1008, false);
  emit(1033, false);
  // the "more messages follow" bit ties the observation messages together
  if (gps)
    emit(1074, galileo);
  if (galileo)
    emit(1094, false);
  return out;
}

} // namespace rtcm
