/// GPS time, broadcast ephemeris decoding, history and orbits.

#include "eph/ephemeris_store.hpp"
#include "support_eph.hpp"

using namespace testing;
using Catch::Approx;
using gnss::GpsTime;

TEST_CASE("GPS time arithmetic", "[time]") {
  GpsTime t = GpsTime::fromWeekTow(2447, 59535.25);
  CHECK(t.week() == 2447);
  CHECK(t.tow() == Approx(59535.25));
  CHECK(t.frac == Approx(0.25));
  GpsTime u = t.plus(-0.5);
  CHECK(u.sec == t.sec - 1);
  CHECK(u.frac == Approx(0.75));
  CHECK(t.since(u) == Approx(0.5));
  CHECK(u < t);
  CHECK(u <= t);
  CHECK_FALSE(t < t);
  CHECK(t <= t);
  CHECK(t == t.plus(0));
}

TEST_CASE("GPS time keeps sub nanosecond resolution", "[time]") {
  GpsTime t = GpsTime::fromWeekTow(2447, 600000);
  CHECK(t.plus(1e-10).since(t) == Approx(1e-10).epsilon(1e-3));
  CHECK(t.plus(-1e-10).since(t) == Approx(-1e-10).epsilon(1e-3));
}

TEST_CASE("GPS time across a week boundary", "[time]") {
  GpsTime t = GpsTime::fromWeekTow(2447, 604799.5).plus(1);
  CHECK(t.week() == 2448);
  CHECK(t.tow() == Approx(0.5));
}

TEST_CASE("time tags resolve to the closest 15 minute interval", "[time]") {
  GpsTime ref = at(59535); // 135 s into its interval
  auto tow = [&](int tag) { return gnss::resolveTimeTag(tag, ref).tow(); };
  CHECK(tow(135) == 59535);
  CHECK(tow(0) == 59400);
  CHECK(tow(150) == 59550);
  CHECK(tow(585) == 59400 + 585); // 450 s ahead: still the future one
  CHECK(tow(586) == 58500 + 586); // rather 449 s back
  CHECK(tow(899) == 58500 + 899);
  // close to the end of an interval a small tag belongs to the next one
  CHECK(gnss::resolveTimeTag(5, at(60299)).tow() == 60305);
  CHECK(gnss::resolveTimeTag(895, at(60301)).tow() == 60295);
  // and across the week
  CHECK(gnss::resolveTimeTag(0, at(604795)).week() == 2448);
}

TEST_CASE("GPS ephemeris decoding", "[ephemeris]") {
  eph::EphemerisStore store;
  Kepler k;
  k.iod = 30;
  CHECK(store.add(rtcm1019(k), at(7000)));
  const eph::Ephemeris *e = store.find({ssrz::GPS, 5}, 30, 8);
  REQUIRE(e);
  CHECK(e->sat() == ssrz::SatId{ssrz::GPS, 5});
  CHECK(e->iod() == 30);
  CHECK(e->toe().tow() == 7200);
  CHECK(e->toc().tow() == 7200);
  CHECK(e->toe().week() == 2447);
  CHECK(e->healthy());
}

TEST_CASE("an IOD of zero is not ignored", "[ephemeris]") {
  eph::EphemerisStore store;
  Kepler k;
  k.iod = 0;
  CHECK(store.add(rtcm1019(k), at(7000)));
  CHECK(store.find({ssrz::GPS, 5}, 0, 8));
}

TEST_CASE("the week number is completed from the reference", "[ephemeris]") {
  eph::EphemerisStore store;
  Kepler k;
  k.toe = k.toc = 0; // just after the week change
  k.week = 2448;
  CHECK(store.add(rtcm1019(k), at(604000, 2447)));
  CHECK(store.find({ssrz::GPS, 5}, k.iod, 8)->toe().week() == 2448);
}

TEST_CASE("Galileo IODs are matched by their low bits", "[ephemeris]") {
  eph::EphemerisStore store;
  Kepler k;
  k.prn = 31;
  k.iod = 776; // 0x308
  k.toe = k.toc = 7200;
  CHECK(store.add(rtcm1046(k), at(7000)));
  ssrz::SatId e31{ssrz::GAL, 31};
  CHECK(store.find(e31, 776, 10));
  CHECK(store.find(e31, 8, 8));
  CHECK_FALSE(store.find(e31, 8, 10));
  CHECK_FALSE(store.find(e31, 776, 0));
  CHECK_FALSE(store.find({ssrz::GPS, 31}, 8, 8));
  CHECK(store.find(e31, 8, 8)->toe().week() == 2447);
}

TEST_CASE("older ephemerides stay available", "[ephemeris]") {
  eph::EphemerisStore store;
  ssrz::SatId g5{ssrz::GPS, 5};
  for (int i = 1; i <= 12; ++i) {
    Kepler k;
    k.iod = i;
    k.toe = k.toc = 7200 + 7200 * i;
    CHECK(store.add(rtcm1019(k), at(7200 * i)));
  }
  CHECK(store.count(g5) == eph::EphemerisStore::kHistory);
  CHECK_FALSE(store.find(g5, 4, 8));
  CHECK(store.find(g5, 5, 8));
  CHECK(store.find(g5, 12, 8));
}

TEST_CASE("the newest of two equal IODs wins", "[ephemeris]") {
  eph::EphemerisStore store;
  Kepler k;
  store.add(rtcm1019(k), at(7000));
  k.toe = k.toc = 14400;
  store.add(rtcm1019(k), at(14000));
  CHECK(store.find({ssrz::GPS, 5}, k.iod, 8)->toe().tow() == 14400);
}

TEST_CASE("repetitions are not stored twice", "[ephemeris]") {
  eph::EphemerisStore store;
  Kepler k;
  CHECK(store.add(rtcm1019(k), at(7000)));
  CHECK_FALSE(store.add(rtcm1019(k), at(7010)));
  CHECK(store.count({ssrz::GPS, 5}) == 1);
  // a change of health replaces the record
  k.health = 1;
  CHECK(store.add(rtcm1019(k), at(7020)));
  CHECK(store.count({ssrz::GPS, 5}) == 1);
  CHECK_FALSE(store.find({ssrz::GPS, 5}, k.iod, 8)->healthy());
}

TEST_CASE("unhealthy Galileo satellite", "[ephemeris]") {
  eph::EphemerisStore store;
  Kepler k;
  k.health = 1;
  store.add(rtcm1046(k), at(7000));
  CHECK_FALSE(store.find({ssrz::GAL, 5}, k.iod, 8)->healthy());
}

TEST_CASE("other and broken messages are ignored", "[ephemeris]") {
  eph::EphemerisStore store;
  CHECK_FALSE(store.add({}, at(0)));
  CHECK_FALSE(store.add({0x3F}, at(0)));
  CHECK_FALSE(store.add(message(1).u(0, 64).bytes(), at(0)));
  BitWriter glonass;
  glonass.u(1020, 12).u(0, 348);
  CHECK_FALSE(store.add(glonass.bytes(), at(0)));
  Bytes cut = rtcm1019(Kepler{});
  cut.resize(20);
  CHECK_FALSE(store.add(cut, at(7000)));
  CHECK_FALSE(store.add(Bytes(2000, 0x3F), at(0)));
  // the store still works
  CHECK(store.add(rtcm1019(Kepler{}), at(7000)));
}

TEST_CASE("circular equatorial orbit", "[ephemeris][orbit]") {
  for (bool galileo : {false, true}) {
    Kepler k;
    eph::EphemerisStore store;
    store.add(galileo ? rtcm1046(k) : rtcm1019(k), at(7000));
    const auto *e = store.find({galileo ? ssrz::GAL : ssrz::GPS, 5}, k.iod, 8);
    REQUIRE(e);
    double a =
        std::pow(std::ldexp(std::lround(std::ldexp(k.sqrtA, 19)), -19), 2);
    double n = std::sqrt((galileo ? kMu : kMuGps) / (a * a * a));
    for (double tk : {-3000.0, 0.0, 1234.5}) {
      double pos[3], clock;
      e->state(at(7200 + tk), pos, clock);
      // angle in the Earth fixed frame
      double angle = n * tk - kEarthRate * (tk + 7200);
      CHECK(pos[0] == Approx(a * std::cos(angle)).margin(1e-3));
      CHECK(pos[1] == Approx(a * std::sin(angle)).margin(1e-3));
      CHECK(pos[2] == Approx(0).margin(1e-6));
      CHECK(clock == Approx(0).margin(1e-15));
    }
  }
}

TEST_CASE("inclined orbit reaches its latitude", "[ephemeris][orbit]") {
  Kepler k;
  k.i0 = 0.25; // 45 degrees
  k.m0 = 0.5;  // a quarter revolution after the node
  eph::EphemerisStore store;
  store.add(rtcm1019(k), at(7000));
  double pos[3], clock;
  store.find({ssrz::GPS, 5}, k.iod, 8)->state(at(7200), pos, clock);
  double radius = std::hypot(std::hypot(pos[0], pos[1]), pos[2]);
  CHECK(pos[2] / radius == Approx(std::sin(M_PI / 4)));
}

TEST_CASE("clock polynomial and relativity", "[ephemeris][orbit]") {
  Kepler k;
  k.e = 0.01;
  k.m0 = 0.5; // eccentric anomaly near 90 degrees
  k.af0 = 1e-4;
  k.af1 = 1e-11;
  eph::EphemerisStore store;
  store.add(rtcm1019(k), at(7000));
  const auto *e = store.find({ssrz::GPS, 5}, k.iod, 8);
  double pos[3], clock;
  e->state(at(7200), pos, clock);
  // Kepler's equation for the eccentric anomaly
  double ecc = 0.01, m = M_PI / 2, ea = m;
  for (int i = 0; i < 20; ++i)
    ea = m + ecc * std::sin(ea);
  double a = k.sqrtA * k.sqrtA;
  double c = 299792458.0;
  double relativity = -2 * std::sqrt(kMuGps * a) * ecc * std::sin(ea) / (c * c);
  CHECK(clock == Approx(1e-4 + relativity).margin(1e-11));
  double later;
  e->state(at(8200), pos, later);
  CHECK(std::fabs(later - clock - 1e-8) < 5e-9);
}
