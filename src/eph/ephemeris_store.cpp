#include "eph/ephemeris_store.hpp"
#include "ssrz/frame.hpp"

#include "rtklib.h"

#include <cstring>
#include <stdexcept>

namespace eph {

namespace {

// RTKLIB's time is seconds since 1970 plus a fraction; the GPS epoch is the
// same instant in both representations.
gtime_t toRtk(const gnss::GpsTime &t) {
  gtime_t r = gpst2time(0, 0);
  r.time += t.sec;
  r.sec = t.frac;
  return r;
}

gnss::GpsTime fromRtk(const gtime_t &t) {
  return {t.time - gpst2time(0, 0).time, t.sec};
}

} // namespace

struct Ephemeris::Data {
  ssrz::SatId sat;
  eph_t eph;
};

Ephemeris::Ephemeris(std::shared_ptr<const Data> data)
    : data_(std::move(data)) {}

ssrz::SatId Ephemeris::sat() const { return data_->sat; }
int Ephemeris::iod() const { return data_->eph.iode; }
gnss::GpsTime Ephemeris::toe() const { return fromRtk(data_->eph.toe); }
gnss::GpsTime Ephemeris::toc() const { return fromRtk(data_->eph.toc); }

bool Ephemeris::healthy() const {
  // GPS: the six health bits. Galileo: RTKLIB packs E5b and E1 health and
  // data validity into svh; any of them set means "do not use".
  return data_->eph.svh == 0;
}

void Ephemeris::state(const gnss::GpsTime &t, double position[3],
                      double &clock) const {
  double variance;
  eph2pos(toRtk(t), &data_->eph, position, &clock, &variance);
}

/// RTKLIB's RTCM3 decoder with its (large) working state.
struct EphemerisStore::Decoder {
  rtcm_t rtcm;
  Decoder() {
    if (!init_rtcm(&rtcm))
      throw std::bad_alloc();
    // Report every ephemeris. By default RTKLIB drops one whose IOD equals the
    // stored one, which also drops a first ephemeris with IOD 0.
    std::strcpy(rtcm.opt, "-EPHALL");
  }
  ~Decoder() { free_rtcm(&rtcm); }
};

EphemerisStore::EphemerisStore() : decoder_(std::make_unique<Decoder>()) {}
EphemerisStore::~EphemerisStore() = default;

bool EphemerisStore::add(const std::vector<uint8_t> &payload,
                         const gnss::GpsTime &reference) {
  if (payload.size() < 2 || payload.size() > 1023)
    return false;
  int type = payload[0] << 4 | payload[1] >> 4;
  if (type != 1019 && type != 1046)
    return false;

  // RTKLIB consumes whole frames byte by byte, so frame the payload again.
  std::vector<uint8_t> frame{0xD3, static_cast<uint8_t>(payload.size() >> 8),
                             static_cast<uint8_t>(payload.size())};
  frame.insert(frame.end(), payload.begin(), payload.end());
  uint32_t crc = ssrz::crc24q(frame.data(), frame.size());
  for (int shift = 16; shift >= 0; shift -= 8)
    frame.push_back(static_cast<uint8_t>(crc >> shift));

  rtcm_t &rtcm = decoder_->rtcm;
  rtcm.time = toRtk(reference);
  int result = 0;
  for (uint8_t byte : frame)
    result = input_rtcm3(&rtcm, byte);
  if (result != 2) // 2 = an ephemeris was decoded
    return false;

  auto data = std::make_shared<Ephemeris::Data>();
  data->eph = rtcm.nav.eph[rtcm.ephsat - 1 + MAXSAT * rtcm.ephset];
  int prn = 0;
  int sys = satsys(rtcm.ephsat, &prn);
  if (sys != SYS_GPS && sys != SYS_GAL)
    return false; // 1019 also carries SBAS
  data->sat = {sys == SYS_GPS ? ssrz::GPS : ssrz::GAL, prn};

  auto &list = history_[data->sat];
  for (auto it = list.begin(); it != list.end(); ++it) {
    if (it->iod() == data->eph.iode && it->toe() == fromRtk(data->eph.toe)) {
      // a repetition; only a changed content (e.g. health) replaces it
      if (it->healthy() == (data->eph.svh == 0))
        return false;
      list.erase(it);
      break;
    }
  }
  list.emplace_back(std::move(data));
  if (list.size() > kHistory)
    list.pop_front();
  return true;
}

const Ephemeris *EphemerisStore::find(const ssrz::SatId &sat, int ssrIod,
                                      int iodBits) const {
  auto list = history_.find(sat);
  if (list == history_.end() || iodBits <= 0)
    return nullptr;
  int mask = iodBits >= 31 ? ~0 : (1 << iodBits) - 1;
  for (auto it = list->second.rbegin(); it != list->second.rend(); ++it)
    if ((it->iod() & mask) == ssrIod)
      return &*it;
  return nullptr;
}

size_t EphemerisStore::count(const ssrz::SatId &sat) const {
  auto list = history_.find(sat);
  return list == history_.end() ? 0 : list->second.size();
}

} // namespace eph
