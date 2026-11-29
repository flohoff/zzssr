#pragma once
/// \file
/// Encoder for broadcast ephemeris messages (RTCM 1019 and 1046), so that the
/// orbit code can be tested against orbits with known analytic solutions.

#include "common/gps_time.hpp"
#include "support.hpp"

namespace testing {

/// The ephemeris fields the tests care about; everything else is zero.
struct Kepler {
  int prn = 5;
  int iod = 17;
  int week = 2447;
  double toe = 7200, toc = 7200; ///< seconds of week
  double sqrtA = 5153.6;         ///< [m^0.5]
  double e = 0;
  double i0 = 0, omega0 = 0, m0 = 0, omega = 0; ///< [semicircles]
  double af0 = 0, af1 = 0;                      ///< [s], [s/s]
  int health = 0;
};

constexpr double kMu = 3.986004418e14;  ///< Galileo
constexpr double kMuGps = 3.9860050e14; ///< GPS
constexpr double kEarthRate = 7.2921151467e-5;

inline long scaled(double v, int exponent) {
  return std::lround(std::ldexp(v, -exponent));
}

inline BitWriter &field(BitWriter &w, long value, unsigned bits) {
  return w.u(static_cast<uint64_t>(value), bits); // two's complement
}

inline Bytes rtcm1019(const Kepler &k) {
  BitWriter w;
  w.u(1019, 12).u(k.prn, 6).u(k.week % 1024, 10).u(0, 4).u(0, 2);
  field(w, 0, 14).u(k.iod, 8).u(std::lround(k.toc / 16), 16);
  field(w, 0, 8);
  field(w, scaled(k.af1, -43), 16);
  field(w, scaled(k.af0, -31), 22).u(k.iod, 10);
  field(w, 0, 16);
  field(w, 0, 16);
  field(w, scaled(k.m0, -31), 32);
  field(w, 0, 16);
  w.u(scaled(k.e, -33), 32);
  field(w, 0, 16);
  w.u(scaled(k.sqrtA, -19), 32).u(std::lround(k.toe / 16), 16);
  field(w, 0, 16);
  field(w, scaled(k.omega0, -31), 32);
  field(w, 0, 16);
  field(w, scaled(k.i0, -31), 32);
  field(w, 0, 16);
  field(w, scaled(k.omega, -31), 32);
  field(w, 0, 24);
  field(w, 0, 8).u(k.health, 6).u(0, 1).u(0, 1);
  return w.bytes();
}

/// Galileo I/NAV. `week` is the GPS week, the message carries GST.
inline Bytes rtcm1046(const Kepler &k) {
  BitWriter w;
  w.u(1046, 12).u(k.prn, 6).u(k.week - 1024, 12).u(k.iod, 10).u(0, 8);
  field(w, 0, 14).u(std::lround(k.toc / 60), 14);
  field(w, 0, 6);
  field(w, scaled(k.af1, -46), 21);
  field(w, scaled(k.af0, -34), 31);
  field(w, 0, 16);
  field(w, 0, 16);
  field(w, scaled(k.m0, -31), 32);
  field(w, 0, 16);
  w.u(scaled(k.e, -33), 32);
  field(w, 0, 16);
  w.u(scaled(k.sqrtA, -19), 32).u(std::lround(k.toe / 60), 14);
  field(w, 0, 16);
  field(w, scaled(k.omega0, -31), 32);
  field(w, 0, 16);
  field(w, scaled(k.i0, -31), 32);
  field(w, 0, 16);
  field(w, scaled(k.omega, -31), 32);
  field(w, 0, 24);
  field(w, 0, 10);
  field(w, 0, 10).u(k.health, 2).u(0, 1).u(0, 2).u(0, 1).u(0, 2);
  return w.bytes();
}

inline gnss::GpsTime at(double tow, int week = 2447) {
  return gnss::GpsTime::fromWeekTow(week, tow);
}

} // namespace testing
