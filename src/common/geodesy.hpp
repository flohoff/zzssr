#pragma once
/// \file
/// Small vector and coordinate helpers.

#include <array>
#include <cmath>

namespace gnss {

/// A vector in the Earth centred, Earth fixed frame unless stated otherwise.
using Vec3 = std::array<double, 3>;

constexpr double kPi = 3.14159265358979323846;
constexpr double kSpeedOfLight = 299792458.0;      ///< [m/s]
constexpr double kEarthRotation = 7.2921151467e-5; ///< [rad/s]
// WGS84 ellipsoid
constexpr double kEquatorRadius = 6378137.0;
constexpr double kFlattening = 1.0 / 298.257223563;

inline double radians(double degrees) { return degrees * kPi / 180; }
inline double degrees(double radians) { return radians * 180 / kPi; }

inline Vec3 operator+(const Vec3 &a, const Vec3 &b) {
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline Vec3 operator-(const Vec3 &a, const Vec3 &b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline Vec3 operator*(double s, const Vec3 &a) {
  return {s * a[0], s * a[1], s * a[2]};
}
inline double dot(const Vec3 &a, const Vec3 &b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline double norm(const Vec3 &a) { return std::sqrt(dot(a, a)); }
inline Vec3 cross(const Vec3 &a, const Vec3 &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
inline Vec3 unit(const Vec3 &a) { return (1 / norm(a)) * a; }

/// Latitude and longitude [rad] and height [m].
struct LatLonHeight {
  double lat = 0, lon = 0, height = 0;
};

/// Position on the WGS84 ellipsoid to ECEF.
inline Vec3 toEcef(const LatLonHeight &p) {
  double e2 = kFlattening * (2 - kFlattening);
  double s = std::sin(p.lat), c = std::cos(p.lat);
  double n = kEquatorRadius / std::sqrt(1 - e2 * s * s);
  return {(n + p.height) * c * std::cos(p.lon),
          (n + p.height) * c * std::sin(p.lon), (n * (1 - e2) + p.height) * s};
}

/// ECEF to geodetic coordinates on the WGS84 ellipsoid.
inline LatLonHeight toGeodetic(const Vec3 &p) {
  double e2 = kFlattening * (2 - kFlattening);
  double rho = std::hypot(p[0], p[1]);
  LatLonHeight g;
  g.lon = std::atan2(p[1], p[0]);
  g.lat = std::atan2(p[2], rho * (1 - e2));
  double n = kEquatorRadius;
  for (int i = 0; i < 8; ++i) {
    double s = std::sin(g.lat);
    n = kEquatorRadius / std::sqrt(1 - e2 * s * s);
    g.lat = std::atan2(p[2] + e2 * n * s, rho);
  }
  g.height = rho / std::cos(g.lat) - n;
  return g;
}

/// East, north and up unit vectors for the vertical given by latitude and
/// longitude. Whether this is the ellipsoidal or the spherical vertical depends
/// on the latitude passed in.
struct LocalFrame {
  Vec3 east, north, up;
  LocalFrame(double lat, double lon)
      : east{-std::sin(lon), std::cos(lon), 0},
        north{-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon),
              std::cos(lat)},
        up{std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon),
           std::sin(lat)} {}
  /// Azimuth (from north over east, 0..2 pi) and elevation of a direction.
  void direction(const Vec3 &d, double &azimuth, double &elevation) const {
    Vec3 u = unit(d);
    azimuth = std::atan2(dot(u, east), dot(u, north));
    if (azimuth < 0)
      azimuth += 2 * kPi;
    // rounding may push the cosine just past 1 for a direction straight up
    elevation = std::asin(std::fmax(-1.0, std::fmin(1.0, dot(u, this->up))));
  }
};

} // namespace gnss
