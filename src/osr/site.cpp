#include "osr/site.hpp"

#include "rtklib.h"

#include <cmath>

namespace osr {

using gnss::cross;
using gnss::dot;
using gnss::unit;
using gnss::Vec3;
using gnss::operator*;
using gnss::operator+;
using gnss::operator-;

namespace {
gtime_t utc(const gnss::GpsTime &t) {
  return gpst2utc(gpst2time(t.week(), t.tow()));
}
} // namespace

Vec3 solidEarthTide(const Vec3 &station, const gnss::GpsTime &t) {
  Vec3 d{};
  tidedisp(utc(t), station.data(), 1, nullptr, nullptr, d.data());
  // RTKLIB includes the permanent deformation; subtract it (IERS conventions,
  // radial and north components as functions of latitude)
  gnss::LatLonHeight g = gnss::toGeodetic(station);
  double p2 = (3 * std::pow(std::sin(g.lat), 2) - 1) / 2;
  double up = -0.1206 * p2 + 0.0001 * p2 * p2;
  double north = (-0.0252 - 0.0001 * p2) * std::sin(2 * g.lat);
  gnss::LocalFrame f(g.lat, g.lon);
  return d - (up * f.up + north * f.north);
}

void satelliteAxes(const Vec3 &satellite, const Vec3 &velocity,
                   Vec3 (&axes)[3]) {
  // velocity relative to the stars
  Vec3 inertial = velocity + cross({0, 0, gnss::kEarthRotation}, satellite);
  Vec3 down = -1.0 / gnss::norm(satellite) * satellite;
  Vec3 y = unit(inertial - dot(inertial, down) * down);
  axes[0] = -1.0 * cross(down, y);
  axes[1] = y;
  axes[2] = down;
}

double phaseWindup(const Vec3 &satellite, const Vec3 &velocity,
                   const Vec3 &receiver) {
  Vec3 axes[3];
  satelliteAxes(satellite, velocity, axes);
  const Vec3 &x = axes[0], &y = axes[1]; // the satellite's dipoles
  // receiver antenna axes: north and west
  gnss::LatLonHeight g = gnss::toGeodetic(receiver);
  gnss::LocalFrame f(g.lat, g.lon);
  Vec3 xr = f.north, yr = -1.0 * f.east;

  // effective dipoles for the line of sight
  Vec3 k = unit(receiver - satellite);
  Vec3 ds = x - dot(k, x) * k - cross(k, y);
  Vec3 dr = xr - dot(k, xr) * k + cross(k, yr);
  double c = dot(ds, dr) / gnss::norm(ds) / gnss::norm(dr);
  double angle = std::acos(std::fmax(-1.0, std::fmin(1.0, c)));
  if (dot(k, cross(ds, dr)) < 0)
    angle = -angle;
  return -angle / (2 * gnss::kPi);
}

double unwrapCycles(double value, double previous) {
  return value + std::round(previous - value);
}

} // namespace osr
