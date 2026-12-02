#include "rtcm/encoder.hpp"
#include "ssrz/signals.hpp"

#include "rtklib.h"

#include <cmath>
#include <cstring>
#include <new>
#include <set>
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
  rtcm_t rtcm{}; ///< cleared because init_rtcm() leaves some fields alone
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

namespace {

/// One observation message type per supported system, in transmission order.
struct System {
  int ssrz, rtklib, message;
};
constexpr System kSystems[] = {{ssrz::GPS, SYS_GPS, 1074},
                               {ssrz::GLO, SYS_GLO, 1084},
                               {ssrz::GAL, SYS_GAL, 1094},
                               {ssrz::BDS, SYS_CMP, 1124}};
/// An MSM holds at most this many satellite and signal combinations.
constexpr size_t kMaxCells = 64;

/// RTKLIB's form of a satellite's observations. False if nothing can be sent.
bool convertSatellite(const convert::SatelliteObservation &sat, int sys,
                      const gtime_t &time, obsd_t &o) {
  int number = satno(sys, sat.sat.id);
  if (!number)
    return false;
  o = {};
  o.time = time;
  o.sat = static_cast<uint8_t>(number);
  bool used = false;
  for (const auto &s : sat.signals) {
    std::string name = ssrz::signalName(sat.sat.sys, s.signal);
    uint8_t code = obs2code(name.c_str());
    int slot = code ? code2idx(sys, code) : -1;
    if (slot < 0)
      continue;
    // The encoder goes by the code, not by the slot: a second signal of a band
    // (or a band beyond the table) takes any free one.
    if (slot >= NFREQ + NEXOBS || o.code[slot])
      for (slot = 0; slot < NFREQ + NEXOBS && o.code[slot]; ++slot) {
      }
    if (slot == NFREQ + NEXOBS)
      continue;
    o.code[slot] = code;
    o.P[slot] = s.code;
    o.L[slot] = s.phase.value_or(0);
    o.LLI[slot] = s.phase && s.slip ? 1 : 0;
    o.SNR[slot] = static_cast<uint16_t>(kSignalStrength / SNR_UNIT + 0.5);
    used = true;
  }
  return used;
}

} // namespace

std::vector<uint8_t> Encoder::encode(
    const gnss::GpsTime &t, const gnss::Vec3 &station,
    const std::vector<convert::SatelliteObservation> &observations) {
  rtcm_t &r = state_->rtcm;
  r.time = gpst2time(t.week(), t.tow());
  for (int i = 0; i < 3; ++i)
    r.sta.pos[i] = station[i];

  // Group the satellites into messages. A system with more satellites than one
  // message holds is spread over several.
  struct Message {
    int type;
    std::vector<obsd_t> satellites;
    std::set<uint8_t> signals;
  };
  std::vector<Message> messages;
  bool glonass = false;
  for (const System &system : kSystems) {
    for (const auto &sat : observations) {
      obsd_t o;
      if (sat.sat.sys != system.ssrz ||
          !convertSatellite(sat, system.rtklib, r.time, o))
        continue;
      if (system.ssrz == ssrz::GLO) {
        // RTKLIB needs the frequency channel to express the phase
        if (sat.sat.id < 1 || sat.sat.id > MAXPRNGLO)
          continue;
        r.nav.glo_fcn[sat.sat.id - 1] = sat.channel + 8;
        glonass = true;
      }
      std::set<uint8_t> signals;
      for (uint8_t code : o.code)
        if (code)
          signals.insert(code);
      if (!messages.empty() && messages.back().type == system.message) {
        Message &m = messages.back();
        std::set<uint8_t> all = m.signals;
        all.insert(signals.begin(), signals.end());
        if (all.size() * (m.satellites.size() + 1) <= kMaxCells) {
          m.satellites.push_back(o);
          m.signals = std::move(all);
          continue;
        }
      }
      messages.push_back({system.message, {o}, std::move(signals)});
    }
  }

  std::vector<uint8_t> out;
  auto emit = [&](int type, bool more) {
    if (gen_rtcm3(&r, type, 0, more))
      out.insert(out.end(), r.buff, r.buff + r.nbyte);
  };
  r.obs.n = 0;
  emit(1006, false);
  emit(1008, false);
  emit(1033, false);
  if (glonass)
    emit(1230, false);
  for (size_t i = 0; i < messages.size(); ++i) {
    r.obs.n = static_cast<int>(messages[i].satellites.size());
    std::copy(messages[i].satellites.begin(), messages[i].satellites.end(),
              r.obs.data);
    // the "more messages follow" bit ties the observation messages together
    emit(messages[i].type, i + 1 < messages.size());
  }
  return out;
}

} // namespace rtcm
