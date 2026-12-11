#include "spartn/generator.hpp"
#include "osr/atmosphere.hpp"
#include "osr/satellite.hpp"
#include "spartn/frame.hpp"
#include "ssrz/signals.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace spartn {

namespace {

/// Corrections that are not within this age of a new epoch are a gap [s].
constexpr double kGap = 1.5;
/// Phase biases beyond this size are reduced by whole carrier cycles [m];
/// the field holds 16.38.
constexpr double kPhaseLimit = 15;

/// A plane through values at the nodes of an area, least squares, nodes row
/// by row from the north-west corner; NaN values are left out. The plane is
/// anchored at the area centre, so offsets are measured from there.
struct Plane {
  double constant = 0; ///< at the centre
  double north = 0;    ///< per degree
  double east = 0;     ///< per degree
};

Plane fitPlane(const Area &area, const std::vector<double> &values,
               bool slopes) {
  double sum = 0, sumN = 0, sumE = 0, nn = 0, ee = 0;
  int count = 0;
  const double rows = (area.latitudeCount - 1) / 2.0;
  const double columns = (area.longitudeCount - 1) / 2.0;
  for (size_t i = 0; i < values.size(); ++i) {
    if (std::isnan(values[i]))
      continue;
    int row = static_cast<int>(i) / area.longitudeCount;
    int column = static_cast<int>(i) % area.longitudeCount;
    double n = (rows - row) * area.latitudeSpacing; // north of the centre
    double e = (column - columns) * area.longitudeSpacing;
    sum += values[i];
    sumN += values[i] * n;
    sumE += values[i] * e;
    nn += n * n;
    ee += e * e;
    ++count;
  }
  Plane p;
  if (!count)
    return p;
  p.constant = sum / count;
  // the nodes are a regular grid around the centre, but with gaps the plane
  // is only approximate, which is good enough for a model
  if (slopes && nn > 0 && ee > 0) {
    p.north = sumN / nn;
    p.east = sumE / ee;
  }
  return p;
}

/// The plane's value at node i.
double planeAt(const Area &area, const Plane &p, int i) {
  int row = i / area.longitudeCount, column = i % area.longitudeCount;
  double n = ((area.latitudeCount - 1) / 2.0 - row) * area.latitudeSpacing;
  double e = (column - (area.longitudeCount - 1) / 2.0) * area.longitudeSpacing;
  return p.constant + p.north * n + p.east * e;
}

/// The constellations the receiver can use, nothing for the others.
bool systemOf(int ssrzSystem, System &out) {
  switch (ssrzSystem) {
  case ssrz::GPS:
    out = System::GPS;
    return true;
  case ssrz::GAL:
    out = System::GAL;
    return true;
  case ssrz::BDS:
    out = System::BDS;
    return true;
  case ssrz::GLO:
    out = System::GLO;
    return true;
  default:
    return false;
  }
}

/// Position of the signals in the bias masks, by RINEX code.
int signalType(System system, const std::string &code) {
  static const std::pair<const char *, int> kGps[] = {
      {"1C", 0}, {"2W", 1}, {"2L", 2}, {"5Q", 3}};
  static const std::pair<const char *, int> kGlonass[] = {{"1C", 0}, {"2C", 1}};
  static const std::pair<const char *, int> kGalileo[] = {
      {"1C", 0}, {"5Q", 1}, {"7Q", 2}, {"8Q", 3}, {"6C", 4}};
  static const std::pair<const char *, int> kBeiDou[] = {
      {"2I", 0}, {"5P", 1}, {"7I", 2}, {"6I", 3},
      {"1P", 4}, {"7P", 5}, {"8P", 6}};
  auto search = [&](const std::pair<const char *, int> *begin, size_t n) {
    for (size_t i = 0; i < n; ++i)
      if (code == begin[i].first)
        return begin[i].second;
    return -1;
  };
  switch (system) {
  case System::GPS:
    return search(kGps, 4);
  case System::GLO:
    return search(kGlonass, 2);
  case System::GAL:
    return search(kGalileo, 5);
  case System::BDS:
    return search(kBeiDou, 7);
  default:
    return -1;
  }
}

/// Width of the ephemeris issue of data of a system's messages.
int iodeBits(System system) {
  return system == System::GAL ? 10 : system == System::GLO ? 7 : 8;
}

/// GLONASS time is UTC plus three hours.
enum : int { kGlonassOffset = 3 * 3600 };

/// BeiDou geostationary satellites broadcast another message format, which
/// a message of the first kind cannot name.
bool beidouGeostationary(int id) { return id <= 5 || id >= 59; }

} // namespace

std::vector<std::pair<ssrz::SatId, int>> Generator::issued() const {
  std::vector<std::pair<ssrz::SatId, int>> out;
  for (const auto &[sat, track] : tracks_)
    if (track.seen == latest_)
      out.emplace_back(sat, track.iode);
  return out;
}

Generator::Generator(const osr::CorrectionStore &corrections,
                     const eph::EphemerisStore &ephemerides,
                     const GeneratorOptions &options)
    : corrections_(corrections), ephemerides_(ephemerides), options_(options),
      aiou_(options.aiou) {}

void Generator::emit(int type, System system, const gnss::GpsTime &t,
                     const std::vector<uint8_t> &payload,
                     std::vector<uint8_t> &out) {
  // the time tag counts in the time scale of the satellite system; BeiDou
  // time runs 14 s behind GPS time
  gnss::GpsTime tag = t;
  if (system == System::BDS)
    tag = t.plus(-14);
  else if (system == System::GLO)
    tag = t.plus(kGlonassOffset - options_.leapSeconds);
  std::vector<uint8_t> frame = encodeFrame(
      type, static_cast<int>(system), tag, options_.solutionId,
      options_.processorId, payload, kDefaultCrc, options_.fullTimeTag);
  out.insert(out.end(), frame.begin(), frame.end());
}

gnss::LatLonHeight Generator::node(int i, double height) const {
  int row = i / area_->longitudeCount, column = i % area_->longitudeCount;
  return {gnss::radians(area_->latitude - row * area_->latitudeSpacing),
          gnss::radians(area_->longitude + column * area_->longitudeSpacing),
          height};
}

/// Keep the area while the rover is well inside; otherwise centre a new one
/// on the rover, at most once in areaChangeInterval.
void Generator::placeArea(const gnss::LatLonHeight &rover,
                          const gnss::GpsTime &t) {
  const double lat = gnss::degrees(rover.lat), lon = gnss::degrees(rover.lon);
  const double spacing = options_.spacing;
  auto margin = [&](double inner) {
    if (!area_)
      return false;
    double south = area_->latitude - (area_->latitudeCount - 1) * spacing;
    double east = area_->longitude + (area_->longitudeCount - 1) * spacing;
    return lat >= south + inner && lat <= area_->latitude - inner &&
           lon >= area_->longitude + inner && lon <= east - inner;
  };
  // a small area leaves less room: a quarter of its extent at most
  const double inner = std::min(spacing, 0.25 * (options_.nodes - 1) * spacing);
  if (margin(inner))
    return;
  // moving towards the edge is tolerated until the change is allowed again,
  // but never beyond the area
  if (margin(0) && areaChanged_ &&
      t.since(*areaChanged_) < options_.areaChangeInterval)
    return;

  Area a;
  a.id = options_.areaId;
  a.latitudeCount = a.longitudeCount = options_.nodes;
  a.latitudeSpacing = a.longitudeSpacing = spacing;
  double half = (options_.nodes - 1) / 2.0 * spacing;
  a.latitude = std::round((lat + half) * 10) / 10;
  a.longitude = std::round((lon - half) * 10) / 10;
  if (area_)
    aiou_ = (aiou_ + 1) % 16;
  area_ = a;
  areaChanged_ = t;
  atmosphereSent_.reset(); // the new area needs its values at once
}

std::optional<Ocb> Generator::ocb(const std::vector<Satellite> &sats,
                                  System system, const gnss::GpsTime &t) {
  Ocb m;
  m.system = system;
  m.siou = options_.siou;
  m.ephemerisType = system == System::GAL ? 1 : 0; // I/NAV
  const int iodeMask = (1 << iodeBits(system)) - 1;

  for (const Satellite &s : sats) {
    if (s.system != system)
      continue;
    const ssrz::SatLowRate &c = s.low->data;
    double age = t.since(s.low->time);

    // The same values as the RTCM converter uses (see osr::satelliteState),
    // with the opposite sign: SPARTN corrections are subtracted.
    if (c.orbit.size() < 3 || c.clock.empty())
      continue;
    double rac[3];
    for (int i = 0; i < 3; ++i)
      rac[i] =
          c.orbit[i] +
          (i < static_cast<int>(c.velocity.size()) ? c.velocity[i] * age : 0);
    double clock = c.clock[0] + (c.clock.size() > 1 ? c.clock[1] * age : 0);
    if (s.high) {
      if (!s.high->data.clock.empty())
        clock += s.high->data.clock[0];
      if (!s.high->data.orbit.empty())
        rac[0] += s.high->data.orbit[0];
    }
    if (std::isnan(clock) || std::isnan(rac[0]) || std::isnan(rac[1]) ||
        std::isnan(rac[2]))
      continue;

    OcbSatellite o;
    o.id = s.sat.id;
    o.ure = options_.ure;
    o.iode = s.ephemeris->iod() & iodeMask;
    o.radial = -rac[0];
    o.along = -rac[1];
    o.cross = -rac[2];
    o.clockCorrection = -clock;
    if (!correctionFits(o.radial) || !correctionFits(o.along) ||
        !correctionFits(o.cross) || !correctionFits(o.clockCorrection))
      continue;

    // how long the satellite and its ephemeris have been free of jumps
    auto [track, isNew] = tracks_.try_emplace(s.sat);
    Track &k = track->second;
    if (isNew) {
      k.started = k.iodeSince = t.plus(-options_.initialContinuity);
      k.iode = o.iode;
    } else if (t.since(k.seen) > kGap) {
      k.started = k.iodeSince = t;
      k.iode = o.iode;
    } else if (k.iode != o.iode) {
      k.started = k.iodeSince = t;
      k.iode = o.iode;
    }
    k.seen = latest_ = t;
    o.continuity = continuityIndicator(t.since(k.started));
    o.iodeContinuity = continuityIndicator(t.since(k.iodeSince));

    // SSRZ phase biases are cycle counts that may have grown by whole cycle
    // ranges to stay continuous; the field is limited, so whole carrier
    // cycles are taken off. A change of that number counts as a jump.
    for (const osr::ContinuousPhaseBias &p : s.low->phase) {
      int type = signalType(system, ssrz::signalName(s.sat.sys, p.signal));
      auto term = osr::phaseBias(*s.low, p.signal);
      if (type < 0 || !term)
        continue;
      double wavelength =
          gnss::kSpeedOfLight / ssrz::carrierFrequency(s.sat.sys, p.signal);
      long wraps = 0;
      double metres = term->metres;
      if (std::fabs(metres) > kPhaseLimit) {
        wraps = std::lround(metres / wavelength);
        metres -= wraps * wavelength;
      }
      if (!correctionFits(metres))
        continue;
      auto [pt, fresh] = phaseTracks_.try_emplace({s.sat, p.signal});
      PhaseTrack &q = pt->second;
      if (fresh)
        q.since = t.plus(-options_.initialContinuity);
      else if (q.slips != term->slips || q.wraps != wraps ||
               t.since(k.seen) > kGap || o.continuity == 0)
        q.since = t;
      q.slips = term->slips;
      q.wraps = static_cast<int>(wraps);
      o.phase.push_back(
          {type, true, continuityIndicator(t.since(q.since)), metres});
    }
    for (const ssrz::CodeBias &b : c.code) {
      int type = signalType(system, ssrz::signalName(s.sat.sys, b.signal));
      auto value = osr::codeBias(*s.low, b.signal);
      if (type >= 0 && value && codeBiasFits(*value))
        o.code.push_back({type, *value});
    }
    auto byType = [](const auto &a, const auto &b) { return a.type < b.type; };
    std::sort(o.phase.begin(), o.phase.end(), byType);
    std::sort(o.code.begin(), o.code.end(), byType);
    if (options_.zero) {
      o.radial = o.along = o.cross = o.clockCorrection = 0;
      for (PhaseBias &b : o.phase)
        b.value = 0;
      for (CodeBias &b : o.code)
        b.value = 0;
    }
    m.satellites.push_back(std::move(o));
  }
  if (m.satellites.empty())
    return std::nullopt;
  std::sort(
      m.satellites.begin(), m.satellites.end(),
      [](const OcbSatellite &a, const OcbSatellite &b) { return a.id < b.id; });
  stats_.satellites[system == System::GPS   ? 0
                    : system == System::GAL ? 1
                    : system == System::BDS ? 2
                                            : 3] =
      static_cast<int>(m.satellites.size());
  return m;
}

std::optional<Troposphere>
Generator::troposphere(const Satellite &any, const gnss::LatLonHeight &rover,
                       const gnss::GpsTime &t) const {
  const int n = area_->nodes();
  // a zenith "satellite": only the elevation matters to the troposphere
  osr::SatelliteState zenith;
  zenith.elevation = gnss::kPi / 2;

  // What the receiver adds to the hydrostatic part, which it derives from
  // the average delay at height 0 and its own height, is everything else:
  // wet delay and the service's corrections.
  std::vector<double> rest(n);
  for (int i = 0; i < n; ++i) {
    gnss::Vec3 at = gnss::toEcef(node(i, rover.height));
    osr::Troposphere t0 = osr::troposphere(any.set, zenith, at, t);
    rest[i] = t0.total() - t0.zenith.dry;
  }
  Troposphere out;
  out.quality = options_.troposphereQuality;
  gnss::LatLonHeight centre = {
      gnss::radians(area_->latitude -
                    (area_->latitudeCount - 1) / 2.0 * area_->latitudeSpacing),
      gnss::radians(area_->longitude + (area_->longitudeCount - 1) / 2.0 *
                                           area_->longitudeSpacing),
      0};
  out.averageHydrostatic = osr::modelZenithDelay(centre, t).dry;
  Plane plane = fitPlane(*area_, rest, options_.gradient);
  out.constant = plane.constant;
  out.gradient = options_.gradient;
  out.gradientLat = plane.north;
  out.gradientLon = plane.east;
  if (options_.grid)
    for (int i = 0; i < n; ++i)
      out.residual.push_back(rest[i] - planeAt(*area_, plane, i));
  return out;
}

bool Generator::atmosphere(const std::vector<Satellite> &sats, System system,
                           const gnss::LatLonHeight &rover,
                           const gnss::GpsTime &t, std::vector<uint8_t> &out) {
  const int n = area_->nodes();
  Hpac m;
  m.system = system;
  m.siou = options_.siou;
  m.aiou = aiou_;
  HpacArea a;
  a.id = area_->id;
  a.nodes = options_.grid ? n : 0;

  if (options_.emptyHpac) {
    // the header and the area, neither troposphere nor ionosphere
    bool any = std::any_of(sats.begin(), sats.end(), [&](const Satellite &s) {
      return s.system == system;
    });
    if (!any)
      return false;
    m.areas = {a};
    emit(kAtmosphere, system, t.plus(-options_.atmosphereLag), encode(m), out);
    return true;
  }

  std::vector<IonosphereSatellite> ions;
  for (const Satellite &s : sats) {
    if (s.system != system || !options_.ionosphere)
      continue;
    // the slant ionosphere at every node, seen from there
    std::vector<double> value(n, NAN);
    int valid = 0;
    for (int i = 0; i < n; ++i) {
      gnss::Vec3 at = gnss::toEcef(node(i, rover.height));
      auto state = osr::satelliteState(*s.ephemeris, *s.low, s.high, t, at);
      if (!state || state->elevation < 0)
        continue;
      osr::Ionosphere iono =
          osr::ionosphere(*s.set, *state, *s.ephemeris, *s.low, at, t);
      // a part the service sends but that has no value here: unknown
      if ((s.set->metadata.gridIono && !iono.gridded) ||
          (s.set->metadata.regIono && !iono.regional))
        continue;
      value[i] = iono.total();
      ++valid;
    }
    if (!valid)
      continue;
    Plane plane = fitPlane(*area_, value, options_.gradient);
    IonosphereSatellite is;
    is.id = s.sat.id;
    is.quality = options_.ionosphereQuality;
    is.constant = plane.constant;
    is.gradient = options_.gradient;
    is.gradientLat = plane.north;
    is.gradientLon = plane.east;
    if (options_.grid)
      for (int i = 0; i < n; ++i)
        is.residual.push_back(value[i] -
                              planeAt(*area_, plane, i)); // NaN stays
    ions.push_back(std::move(is));
  }
  if (options_.ionosphere) {
    if (ions.empty())
      return false;
    std::sort(ions.begin(), ions.end(),
              [](const auto &x, const auto &y) { return x.id < y.id; });
    a.ionosphere = std::move(ions);
  }
  if (options_.troposphere)
    for (const Satellite &s : sats)
      if (s.system == system) {
        a.troposphere = troposphere(s, rover, t);
        break;
      }
  if (!a.ionosphere && !a.troposphere)
    return false;
  m.areas = {a};
  emit(kAtmosphere, system, t.plus(-options_.atmosphereLag), encode(m), out);
  return true;
}

std::vector<uint8_t> Generator::epoch(const convert::Epoch &epoch,
                                      const gnss::LatLonHeight &rover) {
  stats_ = {};
  std::vector<uint8_t> out;
  const gnss::GpsTime &t = epoch.time;

  // the satellites of the epoch that this receiver can use
  std::vector<Satellite> sats;
  for (const convert::SatelliteObservation &o : epoch.observations) {
    System system;
    if (!systemOf(o.sat.sys, system) ||
        (system == System::BDS && beidouGeostationary(o.sat.id)))
      continue;
    osr::CorrectionStore::Usable use =
        corrections_.usable(o.sat, t, rover, 0, 120);
    if (!use.low)
      continue;
    const eph::Ephemeris *e =
        ephemerides_.find(o.sat, use.low->data.iod, use.low->iodBits);
    if (!e)
      continue;
    sats.push_back({o.sat, system, use.low, corrections_.highRate(*use.low, t),
                    e, use.atmosphere});
  }
  if (sats.empty())
    return out;

  placeArea(rover, t);
  if (options_.atmosphere &&
      (!atmosphereSent_ ||
       t.since(*atmosphereSent_) >= options_.atmosphereInterval)) {
    std::vector<uint8_t> frames;
    if (options_.hpac)
      for (System s : {System::GPS, System::GLO, System::GAL, System::BDS})
        stats_.atmosphere |= atmosphere(sats, s, rover, t, frames);
    if (stats_.atmosphere || !options_.hpac) {
      if (options_.gad) {
        Gad g;
        g.siou = options_.siou;
        g.aiou = aiou_;
        g.areas = {*area_};
        emit(kAreaDefinition, System::GPS, t.plus(-options_.atmosphereLag),
             encode(g), out);
      }
      out.insert(out.end(), frames.begin(), frames.end());
      atmosphereSent_ = t;
    }
  }

  // the set ends with the last message of the epoch
  std::vector<Ocb> messages;
  for (System s : {System::GPS, System::GLO, System::GAL, System::BDS})
    if (auto m = ocb(sats, s, t))
      messages.push_back(std::move(*m));
  if (!messages.empty())
    messages.back().endOfSet = true;
  for (const Ocb &m : messages)
    emit(kOrbitClockBias, m.system, t, encode(m), out);
  stats_.bytes = out.size();
  return out;
}

} // namespace spartn
