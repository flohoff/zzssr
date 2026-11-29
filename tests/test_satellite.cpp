/// Satellite components of an observation.

#include "osr/satellite.hpp"
#include "ssrz/signals.hpp"
#include "support_eph.hpp"

using namespace testing;
using Catch::Approx;
using osr::kSpeedOfLight;
using osr::Vec3;

namespace {

double length(const Vec3 &v) {
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/// A satellite on a circular equatorial orbit that is above longitude 0 at the
/// ephemeris reference time of second 7200.
struct Fixture {
  eph::EphemerisStore store;
  osr::LowRateEntry low;
  Vec3 receiver{6378137.0, 0, 0}; ///< on the equator at longitude 0
  gnss::GpsTime t = at(7200.075);

  Fixture(double af0 = 0) {
    Kepler k;
    // cancel the Earth rotation accumulated since the start of the week
    k.omega0 = std::remainder(kEarthRate * 7200 / M_PI, 2.0);
    k.af0 = af0;
    store.add(rtcm1019(k), at(7000));
    low.time = at(7200);
    low.interval = 30;
    low.iodBits = 8;
    low.data.sat = {ssrz::GPS, 5};
    low.data.iod = k.iod;
    low.data.clock = {0};
    low.data.orbit = {0, 0, 0};
  }
  const eph::Ephemeris &ephemeris() {
    return *store.find(low.data.sat, low.data.iod, 8);
  }
  osr::SatelliteState state(const osr::HighRateEntry *high = nullptr) {
    auto s = osr::satelliteState(ephemeris(), low, high, t, receiver);
    REQUIRE(s);
    return *s;
  }
};

} // namespace

TEST_CASE("orbit correction axes", "[satellite]") {
  // satellite on the x axis flying along y: radial x, along y, cross z
  Vec3 p{26e6, 0, 0}, v{0, 3000, 0};
  CHECK(osr::orbitCorrection(p, v, {1, 0, 0}) == Vec3{1, 0, 0});
  CHECK(osr::orbitCorrection(p, v, {0, 1, 0}) == Vec3{0, 1, 0});
  CHECK(osr::orbitCorrection(p, v, {0, 0, 1}) == Vec3{0, 0, 1});
}

TEST_CASE("orbit correction frame follows the velocity", "[satellite]") {
  // velocity with a radial component: along follows it, radial stays
  // perpendicular to it
  Vec3 p{1, 0, 0}, v{3, 4, 0};
  Vec3 along = osr::orbitCorrection(p, v, {0, 1, 0});
  CHECK(along[0] == Approx(0.6));
  CHECK(along[1] == Approx(0.8));
  Vec3 radial = osr::orbitCorrection(p, v, {1, 0, 0});
  CHECK(radial[0] == Approx(0.8));
  CHECK(radial[1] == Approx(-0.6));
  Vec3 any = osr::orbitCorrection(p, v, {1, 2, 3});
  CHECK(length(any) == Approx(std::sqrt(14.0)));
}

TEST_CASE("geometric range includes Earth rotation", "[satellite]") {
  Vec3 s{20e6, 10e6, 5e6}, r{4e6, 1e6, 4.8e6};
  Vec3 d{s[0] - r[0], s[1] - r[1], s[2] - r[2]};
  double extra = kEarthRate * (s[0] * r[1] - s[1] * r[0]) / kSpeedOfLight;
  CHECK(osr::geometricRange(s, r) == Approx(length(d) + extra).margin(1e-6));
  CHECK(extra < -4); // several metres, not negligible
}

TEST_CASE("satellite in the zenith", "[satellite]") {
  Fixture f;
  auto s = f.state();
  double a = length(s.broadcast);
  CHECK(s.range == Approx(a - 6378137.0).margin(1.0));
  CHECK(f.t.since(s.transmitTime) == Approx(s.range / kSpeedOfLight));
  CHECK(s.elevation == Approx(M_PI / 2).margin(1e-3));
  CHECK(s.orbit == 0);
  CHECK(s.position == s.broadcast);
  CHECK(s.lowRateClock == 0);
  CHECK(s.highRateClock == 0);
}

TEST_CASE("azimuth and elevation", "[satellite]") {
  Fixture f;
  // 30 degrees further west on the equator: the satellite is to the east
  double lon = -M_PI / 6;
  f.receiver = {6378137.0 * std::cos(lon), 6378137.0 * std::sin(lon), 0};
  auto east = f.state();
  CHECK(east.azimuth == Approx(M_PI / 2).margin(1e-3));
  CHECK(east.elevation > 0.7);
  CHECK(east.elevation < 0.9);
  // 30 degrees north of the equator: it is to the south
  double lat = M_PI / 6;
  f.receiver = {6378137.0 * std::cos(lat), 0, 6356752.0 * std::sin(lat)};
  CHECK(f.state().azimuth == Approx(M_PI).margin(1e-3));
  // west
  f.receiver = {6378137.0 * std::cos(-lon), 6378137.0 * std::sin(-lon), 0};
  CHECK(f.state().azimuth == Approx(3 * M_PI / 2).margin(1e-3));
}

TEST_CASE("clock terms have the observation's sign", "[satellite][clock]") {
  Fixture f(1e-4); // satellite clock 100 us ahead
  f.low.data.clock = {1.25};
  osr::HighRateEntry high{at(7200), {f.low.data.sat, {-0.5}, {}}};
  auto s = f.state(&high);
  CHECK(s.broadcastClock == Approx(-1e-4 * kSpeedOfLight).margin(1e-3));
  CHECK(s.lowRateClock == -1.25);
  CHECK(s.highRateClock == 0.5);
  CHECK(s.common() == Approx(s.range + s.broadcastClock - 0.75 + s.shapiro));
}

TEST_CASE("clock and orbit polynomials", "[satellite][clock]") {
  Fixture f;
  f.t = at(7220);
  f.low.data.clock = {1.0, 0.01};
  f.low.data.orbit = {1.0, 0, 0};
  f.low.data.velocity = {0.1, 0, 0};
  auto s = f.state();
  CHECK(s.lowRateClock == Approx(-1.2));
  // radial correction of 1 + 20 * 0.1 = 3 m away from the Earth
  CHECK(s.orbit == Approx(3.0).margin(1e-3));
  CHECK(length(s.position) - length(s.broadcast) == Approx(3.0).margin(1e-4));
}

TEST_CASE("high rate radial orbit adds to the low rate one", "[satellite]") {
  Fixture f;
  f.low.data.orbit = {1.0, 0, 0};
  osr::HighRateEntry high{at(7200), {f.low.data.sat, {0}, {0.5}}};
  CHECK(f.state(&high).orbit == Approx(1.5).margin(1e-3));
}

TEST_CASE("along and cross track barely change the zenith range",
          "[satellite]") {
  Fixture f;
  f.low.data.orbit = {0, 5, 7};
  auto s = f.state();
  CHECK(std::fabs(s.orbit) < 1e-3);
  Vec3 d{s.position[0] - s.broadcast[0], s.position[1] - s.broadcast[1],
         s.position[2] - s.broadcast[2]};
  CHECK(length(d) == Approx(std::sqrt(74.0)));
}

TEST_CASE("Shapiro delay", "[satellite]") {
  Fixture f;
  auto s = f.state();
  double rs = length(s.position), rr = 6378137.0;
  double expected =
      2 * 3.986004418e14 / (kSpeedOfLight * kSpeedOfLight) * std::log(rs / rr);
  CHECK(s.shapiro == Approx(expected).margin(1e-6));
  CHECK(s.shapiro > 0.01);
}

TEST_CASE("invalid corrections give no state", "[satellite]") {
  Fixture f;
  auto none = [&](const osr::HighRateEntry *high = nullptr) {
    return !osr::satelliteState(f.ephemeris(), f.low, high, f.t, f.receiver);
  };
  f.low.data.clock = {NAN};
  CHECK(none());
  f.low.data.clock = {};
  CHECK(none());
  f.low.data.clock = {0};
  f.low.data.orbit = {0, NAN, 0};
  CHECK(none());
  f.low.data.orbit = {0, 0, 0};
  osr::HighRateEntry bad{at(7200), {f.low.data.sat, {NAN}, {}}};
  CHECK(none(&bad));
  CHECK_FALSE(none());
}

TEST_CASE("code biases change sign", "[satellite][bias]") {
  osr::LowRateEntry low;
  low.data.sat = {ssrz::GPS, 5};
  low.data.code = {{0, 0.0}, {11, -0.886}, {15, NAN}};
  CHECK(osr::codeBias(low, 0) == 0.0);
  CHECK(osr::codeBias(low, 11) == 0.886);
  CHECK_FALSE(osr::codeBias(low, 15));
  CHECK_FALSE(osr::codeBias(low, 1));
}

TEST_CASE("phase biases in metres", "[satellite][bias]") {
  osr::LowRateEntry low;
  low.data.sat = {ssrz::GPS, 5};
  low.phase = {{0, 0.092, 3}, {11, -1.0, 0}};
  auto l1 = osr::phaseBias(low, 0);
  REQUIRE(l1);
  CHECK(l1->metres == Approx(-0.092 * kSpeedOfLight / 1575.42e6));
  CHECK(l1->slips == 3);
  CHECK(osr::phaseBias(low, 11)->metres == Approx(kSpeedOfLight / 1227.60e6));
  CHECK_FALSE(osr::phaseBias(low, 15));
  low.data.sat.sys = ssrz::GLO; // every satellite has its own frequency
  CHECK(osr::phaseBias(low, 0, -4)->metres ==
        Approx(-0.092 * kSpeedOfLight / 1599.75e6));
}

TEST_CASE("carrier frequencies and signal bits", "[signals]") {
  using ssrz::carrierFrequency;
  using ssrz::signalBit;
  auto f = [](int sys, const char *name) {
    return carrierFrequency(sys, signalBit(sys, name));
  };
  CHECK(f(ssrz::GPS, "1C") == 1575.42e6);
  CHECK(f(ssrz::GPS, "2W") == 1227.60e6);
  CHECK(f(ssrz::GPS, "5Q") == 1176.45e6);
  CHECK(f(ssrz::GAL, "1C") == 1575.42e6);
  CHECK(f(ssrz::GAL, "5Q") == 1176.45e6);
  CHECK(f(ssrz::GAL, "7Q") == 1207.14e6);
  CHECK(f(ssrz::GAL, "8Q") == 1191.795e6);
  CHECK(f(ssrz::GAL, "6C") == 1278.75e6);
  CHECK(f(ssrz::BDS, "2I") == 1561.098e6);
  CHECK(f(ssrz::BDS, "6I") == 1268.52e6);
  CHECK(f(ssrz::BDS, "7I") == 1207.14e6);
  CHECK(f(ssrz::GLO, "1C") == 1602e6); // channel 0
  CHECK(carrierFrequency(ssrz::GLO, signalBit(ssrz::GLO, "1C"), 6) ==
        1605.375e6);
  CHECK(carrierFrequency(ssrz::GLO, signalBit(ssrz::GLO, "2P"), -7) ==
        1242.9375e6);
  CHECK(carrierFrequency(ssrz::GPS, 31) == 0);
  CHECK(signalBit(ssrz::GPS, "1C") == 0);
  CHECK(signalBit(ssrz::GAL, "7Q") == 9);
  CHECK(signalBit(ssrz::GPS, "9Z") == -1);
}
