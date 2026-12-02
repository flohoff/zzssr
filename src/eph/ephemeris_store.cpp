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

/// GLONASS broadcasts a state vector, the other systems orbital elements.
struct Ephemeris::Data {
  ssrz::SatId sat;
  eph_t eph;   ///< unused for GLONASS
  geph_t geph; ///< GLONASS only
  bool glonass() const { return sat.sys == ssrz::GLO; }
};

Ephemeris::Ephemeris(std::shared_ptr<const Data> data)
    : data_(std::move(data)) {}

ssrz::SatId Ephemeris::sat() const { return data_->sat; }
int Ephemeris::iod() const {
  if (data_->glonass())
    return data_->geph.iode;
  // BeiDou broadcasts no usable issue number. Corrections name an ephemeris by
  // its reference time instead: units of 720 s of BDT, modulo 240.
  if (data_->sat.sys == ssrz::BDS)
    return static_cast<int>(data_->eph.toes) / 720 % 240;
  return data_->eph.iode;
}
gnss::GpsTime Ephemeris::toe() const {
  return fromRtk(data_->glonass() ? data_->geph.toe : data_->eph.toe);
}
gnss::GpsTime Ephemeris::toc() const {
  return fromRtk(data_->glonass() ? data_->geph.toe : data_->eph.toc);
}
int Ephemeris::channel() const {
  return data_->glonass() ? data_->geph.frq : 0;
}

bool Ephemeris::healthy() const {
  // GPS, BeiDou, GLONASS: the broadcast health bits. Galileo: RTKLIB packs E5b
  // and E1 health and data validity into svh; any of them set means "do not
  // use".
  return (data_->glonass() ? data_->geph.svh : data_->eph.svh) == 0;
}

void Ephemeris::state(const gnss::GpsTime &t, double position[3],
                      double &clock) const {
  double variance;
  if (data_->glonass())
    geph2pos(toRtk(t), &data_->geph, position, &clock, &variance);
  else
    eph2pos(toRtk(t), &data_->eph, position, &clock, &variance);
}

/// Replace the week of a GPS ephemeris decoded by RTKLIB.
///
/// Message 1019 carries the week modulo 1024. RTKLIB completes it from the
/// system clock, which a device may not have set, and then moves it by a week
/// if that brings toe closer to the time of reception. With a wrong clock both
/// steps go wrong, so both are repeated here from the week as sent.
/// \param payload  the message, at least as long as RTKLIB requires
static void setGpsWeek(eph_t &e, const std::vector<uint8_t> &payload,
                       const gnss::GpsTime &reference) {
  constexpr int kCycle = 1024;
  constexpr double kHalfWeek = gnss::GpsTime::kWeek / 2;
  // ten bits after message number (12) and satellite (6)
  int sent = (payload[2] & 0x3F) << 4 | payload[3] >> 4;
  // the week with these bits that is closest to the reference
  int ahead = ((sent - reference.week()) % kCycle + kCycle) % kCycle;
  int week = reference.week() + ahead - (ahead > kCycle / 2 ? kCycle : 0);
  double age = reference.since(gnss::GpsTime::fromWeekTow(week, e.toes));
  if (age > kHalfWeek)
    ++week;
  else if (age <= -kHalfWeek)
    --week;
  // toc belongs to the same week as toe
  double toc = timediff(e.toc, gpst2time(e.week, 0));
  e.week = week;
  e.toe = gpst2time(week, e.toes);
  e.toc = gpst2time(week, toc);
}

/// RTKLIB's RTCM3 decoder with its (large) working state.
struct EphemerisStore::Decoder {
  rtcm_t rtcm{}; ///< cleared because init_rtcm() leaves some fields alone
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
  if (type != 1019 && type != 1020 && type != 1042 && type != 1046)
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
  int prn = 0;
  switch (satsys(rtcm.ephsat, &prn)) {
  case SYS_GPS:
    data->sat = {ssrz::GPS, prn};
    break;
  case SYS_GLO:
    data->sat = {ssrz::GLO, prn};
    break;
  case SYS_GAL:
    data->sat = {ssrz::GAL, prn};
    break;
  case SYS_CMP:
    data->sat = {ssrz::BDS, prn};
    break;
  default:
    return false; // 1019 also carries SBAS
  }
  if (data->glonass())
    data->geph = rtcm.nav.geph[prn - 1];
  else
    data->eph = rtcm.nav.eph[rtcm.ephsat - 1 + MAXSAT * rtcm.ephset];
  if (data->sat.sys == ssrz::GPS)
    setGpsWeek(data->eph, payload, reference);

  Ephemeris added{data};
  auto &list = history_[data->sat];
  for (auto it = list.begin(); it != list.end(); ++it) {
    if (it->iod() == added.iod() && it->toe() == added.toe()) {
      // a repetition; only a changed content (e.g. health) replaces it
      if (it->healthy() == added.healthy())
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

const Ephemeris *EphemerisStore::latest(const ssrz::SatId &sat) const {
  auto list = history_.find(sat);
  return list == history_.end() ? nullptr : &list->second.back();
}

size_t EphemerisStore::count(const ssrz::SatId &sat) const {
  auto list = history_.find(sat);
  return list == history_.end() ? 0 : list->second.size();
}

} // namespace eph
