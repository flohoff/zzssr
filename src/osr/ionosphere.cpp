#include "osr/ionosphere.hpp"

#include <algorithm>
#include <cmath>

namespace osr {

using gnss::kPi;
using gnss::Vec3;
using gnss::operator*;
using gnss::operator-;

namespace {

double clampedAsin(double x) { return std::asin(std::clamp(x, -1.0, 1.0)); }

/// Fully normalised associated Legendre function of degree n and order m at x,
/// without the Condon-Shortley sign.
double legendre(int n, int m, double x) {
  double pmm = 1;
  for (int k = 1; k <= m; ++k)
    pmm *= (2 * k - 1) * std::sqrt(1 - x * x);
  double p = pmm;
  if (n > m) {
    double previous = pmm;
    p = x * (2 * m + 1) * pmm;
    for (int k = m + 2; k <= n; ++k) {
      double next = ((2 * k - 1) * x * p - (k + m - 1) * previous) / (k - m);
      previous = p;
      p = next;
    }
  }
  double factorials = 1; // (n - m)! / (n + m)!
  for (int k = n - m + 1; k <= n + m; ++k)
    factorials /= k;
  return p * std::sqrt((2 * n + 1) * (m ? 2 : 1) * factorials);
}

Vec3 onSphere(double lat, double lon) {
  return {std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon),
          std::sin(lat)};
}

} // namespace

PiercePoint piercePoint(const Vec3 &receiver, const Vec3 &satellite,
                        double height, double receiverRadius) {
  double radius = gnss::norm(receiver);
  double lat = clampedAsin(receiver[2] / radius);
  double lon = std::atan2(receiver[1], receiver[0]);
  if (receiverRadius > 0)
    radius = receiverRadius;

  double azimuth, elevation;
  gnss::LocalFrame(lat, lon).direction(satellite - receiver, azimuth,
                                       elevation);
  // angle at the Earth centre between receiver and pierce point
  double psi =
      kPi / 2 - elevation -
      clampedAsin(radius / (kIonoRadius + height) * std::cos(elevation));

  PiercePoint p;
  p.lat = clampedAsin(std::sin(lat) * std::cos(psi) +
                      std::cos(lat) * std::sin(psi) * std::cos(azimuth));
  double d = clampedAsin(std::sin(psi) * std::sin(azimuth) / std::cos(p.lat));
  // beyond a pole the longitude is on the opposite side
  double along = std::tan(psi) * std::cos(azimuth);
  bool overPole = lat >= 0 ? along > std::tan(kPi / 2 - lat)
                           : -along > std::tan(kPi / 2 + lat);
  p.lon = overPole ? lon + kPi - d : lon + d;
  p.mapping = 1 / std::sin(elevation + psi);
  return p;
}

double globalIonosphere(const ssrz::VtecMeta &meta, const ssrz::Vtec &data,
                        const Vec3 &receiver, const Vec3 &satellite,
                        const gnss::GpsTime &t) {
  // model integers: coefficient count, layers, degree, order;
  // floats: reference time, layer height [km]
  if (data.coef.empty() || meta.model.ints.size() < 4 ||
      meta.model.floats.size() < 2)
    return 0;
  int degree = meta.model.ints[2], order = meta.model.ints[3];
  PiercePoint p =
      piercePoint(receiver, satellite, meta.model.floats[1] * 1000.0);
  // longitude relative to the Sun, peak of the electron content at 14 h
  double timeOfDay = std::fmod(t.tow(), 86400.0);
  double lon = p.lon + (timeOfDay - 50400) * 2 * kPi / 86400;
  double x = std::sin(p.lat);

  // Coefficient order (not given by the spec): first all cosine terms, order by
  // order and within an order by degree, then the sine terms likewise.
  double vtec = 0;
  size_t i = 0;
  for (bool sine : {false, true}) {
    for (int m = sine ? 1 : 0; m <= order; ++m) {
      for (int n = m; n <= degree; ++n, ++i) {
        if (i >= data.coef.size() || std::isnan(data.coef[i]))
          continue;
        vtec += data.coef[i] * legendre(n, m, x) *
                (sine ? std::sin(m * lon) : std::cos(m * lon));
      }
    }
  }
  return p.mapping * vtec;
}

Vec3 regionalOrigin(const ssrz::RegIonoMeta &meta) {
  // floats: shell height [km], latitude, longitude [deg], height [m]
  const auto &f = meta.model.floats;
  if (f.size() < 4)
    return {gnss::kEquatorRadius, 0, 0};
  return gnss::toEcef(
      {gnss::radians(f[1]), gnss::radians(f[2]), static_cast<double>(f[3])});
}

double regionalIonosphere(const ssrz::RegIonoMeta &meta,
                          const std::vector<double> &c, const Vec3 &receiver,
                          const Vec3 &satellite, const Vec3 &satelliteAtStart,
                          const gnss::GpsTime &t, const gnss::GpsTime &start) {
  if (meta.model.floats.empty() || c.empty())
    return 0;
  double height = meta.model.floats[0] * 1000.0;
  PiercePoint p = piercePoint(receiver, satellite, height);
  PiercePoint o = piercePoint(regionalOrigin(meta), satelliteAtStart, height);
  // the origin keeps its position relative to the Sun
  double originLon = o.lon - t.since(start) * kPi / 43200;

  // Coordinates of the pierce point in a transverse Mercator system around the
  // origin: distance from the origin's meridian (east) and along it (north).
  Vec3 origin = onSphere(o.lat, originLon);
  Vec3 point = onSphere(p.lat, p.lon);
  Vec3 meridianNormal = gnss::unit(gnss::cross({0, 0, 1}, origin));
  double side = gnss::dot(meridianNormal, point);
  Vec3 inMeridian = gnss::unit(point - side * meridianNormal);
  double north = clampedAsin(gnss::norm(gnss::cross(inMeridian, origin)));
  if (inMeridian[2] < origin[2])
    north = -north;
  double x = 6.37 * north;             // in units of 1000 km
  double y = 6.37 * clampedAsin(side); // positive towards east

  // two dimensional Chebyshev polynomial; T0 = 1, T1 = x, T2 = 2x^2 - 1
  auto t2 = [](double v) { return 2 * v * v - 1; };
  // order of c: a00, a01, a10, a11, a02, a20 with a(north, east)
  const double basis[6] = {1, y, x, x * y, t2(y), t2(x)};
  double vtec = 0;
  for (size_t i = 0; i < c.size() && i < 6; ++i)
    if (!std::isnan(c[i]))
      vtec += c[i] * basis[i];
  return p.mapping * vtec;
}

double gridMapping(const Vec3 &receiver, const Vec3 &satellite) {
  return piercePoint(receiver, satellite, kGridShellHeight, kIonoRadius)
      .mapping;
}

} // namespace osr
