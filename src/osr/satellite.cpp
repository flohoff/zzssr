#include "osr/satellite.hpp"
#include "ssrz/signals.hpp"

#include <cmath>

namespace osr {

using gnss::cross;
using gnss::dot;
using gnss::kEarthRotation;
using gnss::norm;
using gnss::operator-;
using gnss::unit;

namespace {
constexpr double kGM = 3.986004418e14; ///< Earth, [m^3/s^2]
} // namespace

Vec3 orbitCorrection(const Vec3 &position, const Vec3 &velocity,
                     const Vec3 &rac) {
  Vec3 along = unit(velocity);
  Vec3 normal = unit(cross(position, velocity));
  Vec3 radial = cross(along, normal);
  Vec3 d;
  for (int i = 0; i < 3; ++i)
    d[i] = radial[i] * rac[0] + along[i] * rac[1] + normal[i] * rac[2];
  return d;
}

double geometricRange(const Vec3 &s, const Vec3 &r) {
  // first order correction for the frame rotating while the signal travels
  return norm(s - r) +
         kEarthRotation * (s[0] * r[1] - s[1] * r[0]) / kSpeedOfLight;
}

std::optional<SatelliteState> satelliteState(const eph::Ephemeris &ephemeris,
                                             const LowRateEntry &low,
                                             const HighRateEntry *high,
                                             const gnss::GpsTime &t,
                                             const Vec3 &receiver) {
  const ssrz::SatLowRate &c = low.data;
  // polynomial terms count from the start of the update interval
  double age = t.since(low.time);

  Vec3 rac{};
  for (size_t i = 0; i < 3 && i < c.orbit.size(); ++i) {
    rac[i] = c.orbit[i];
    if (i < c.velocity.size())
      rac[i] += c.velocity[i] * age;
  }
  double clock = c.clock.empty() ? NAN : c.clock[0];
  if (c.clock.size() > 1)
    clock += c.clock[1] * age;
  double rapid = high && !high->data.clock.empty() ? high->data.clock[0] : 0;
  double radialRapid =
      high && !high->data.orbit.empty() ? high->data.orbit[0] : 0;
  rac[0] += std::isnan(radialRapid) ? 0 : radialRapid;
  // a value flagged invalid makes the satellite unusable
  if (std::isnan(clock) || std::isnan(rapid) || std::isnan(rac[0]) ||
      std::isnan(rac[1]) || std::isnan(rac[2]))
    return std::nullopt;

  SatelliteState s;
  double travel = 0.075; // typical value to start with
  double broadcastClock = 0;
  for (int i = 0; i < 4; ++i) {
    s.transmitTime = t.plus(-travel);
    ephemeris.state(s.transmitTime, s.broadcast.data(), broadcastClock);
    if (norm(s.broadcast) < gnss::kEquatorRadius)
      return std::nullopt;
    // velocity by differencing; the corrections' frame depends on its
    // direction only
    const double step = 1e-3;
    Vec3 later;
    double unused;
    ephemeris.state(s.transmitTime.plus(step), later.data(), unused);
    Vec3 velocity = later - s.broadcast;
    for (double &v : velocity)
      v /= step;
    s.velocity = velocity;
    Vec3 d = orbitCorrection(s.broadcast, velocity, rac);
    for (int k = 0; k < 3; ++k)
      s.position[k] = s.broadcast[k] + d[k];
    s.range = geometricRange(s.position, receiver);
    travel = s.range / kSpeedOfLight;
  }

  s.orbit = s.range - geometricRange(s.broadcast, receiver);
  // a satellite clock that is ahead shortens the observation
  s.broadcastClock = -kSpeedOfLight * broadcastClock;
  s.lowRateClock = -clock;
  s.highRateClock = -rapid;

  double rs = norm(s.position), rr = norm(receiver);
  double distance = norm(s.position - receiver);
  s.shapiro = 2 * kGM / (kSpeedOfLight * kSpeedOfLight) *
              std::log((rs + rr + distance) / (rs + rr - distance));

  // The direction is taken to where the satellite was in the frame of the
  // reception time: the Earth turned by a few hundred metres at orbit height
  // while the signal travelled. Like the reference converter this uses the
  // broadcast position; the orbit correction would change the angles by about
  // 5e-6 degrees only.
  double turned = kEarthRotation * s.range / kSpeedOfLight;
  s.seen = {s.broadcast[0] + turned * s.broadcast[1],
            s.broadcast[1] - turned * s.broadcast[0], s.broadcast[2]};

  // direction in the local horizon system
  gnss::LatLonHeight g = gnss::toGeodetic(receiver);
  gnss::LocalFrame(g.lat, g.lon)
      .direction(s.seen - receiver, s.azimuth, s.elevation);
  return s;
}

std::optional<double> codeBias(const LowRateEntry &low, int signal) {
  for (const ssrz::CodeBias &b : low.data.code)
    if (b.signal == signal && !std::isnan(b.value))
      return -b.value;
  return std::nullopt;
}

std::optional<PhaseTerm> phaseBias(const LowRateEntry &low, int signal,
                                   int channel) {
  double frequency = ssrz::carrierFrequency(low.data.sat.sys, signal, channel);
  if (frequency <= 0)
    return std::nullopt;
  for (const ContinuousPhaseBias &b : low.phase)
    if (b.signal == signal)
      return PhaseTerm{-b.cycles * kSpeedOfLight / frequency, b.slips};
  return std::nullopt;
}

} // namespace osr
