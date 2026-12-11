/// Ionosphere, troposphere, grid interpolation and the storage of atmospheric
/// corrections. Expected values are worked out by hand for simple geometries;
/// agreement with real output of the reference converter is checked by
/// tools/ssicompare.

#include "osr/atmosphere.hpp"
#include "osr/grid_interpolation.hpp"
#include "osr/ionosphere.hpp"
#include "support_eph.hpp"

using namespace testing;
using Catch::Approx;
using gnss::kPi;
using gnss::radians;
using gnss::Vec3;

namespace {

/// A satellite at the given azimuth and elevation [deg] as seen from `from` on
/// the spherical Earth, 20000 km away.
Vec3 skyPoint(const Vec3 &from, double azimuth, double elevation) {
  double r = gnss::norm(from);
  gnss::LocalFrame f(std::asin(from[2] / r), std::atan2(from[1], from[0]));
  double az = radians(azimuth), el = radians(elevation);
  Vec3 d;
  for (int i = 0; i < 3; ++i)
    d[i] =
        std::cos(el) * (std::sin(az) * f.east[i] + std::cos(az) * f.north[i]) +
        std::sin(el) * f.up[i];
  using gnss::operator+;
  using gnss::operator*;
  return from + 2e7 * d;
}

Vec3 onSphere(double lat, double lon, double radius = osr::kIonoRadius) {
  return {radius * std::cos(radians(lat)) * std::cos(radians(lon)),
          radius * std::cos(radians(lat)) * std::sin(radians(lon)),
          radius * std::sin(radians(lat))};
}

/// A one chain grid with points given in degrees.
ssrz::Grid grid(int id, const std::vector<std::pair<double, double>> &points) {
  ssrz::Grid g;
  g.id = id;
  g.chains.resize(1);
  for (auto [lat, lon] : points)
    g.chains[0].points.push_back({radians(lat), radians(lon), 0});
  return g;
}

} // namespace

// --- geodesy ----------------------------------------------------------------

TEST_CASE("geodetic coordinates and back", "[geodesy]") {
  for (double lat : {-80.0, -10.0, 0.0, 50.0, 89.0}) {
    for (double lon : {-170.0, -1.0, 10.0, 179.0}) {
      for (double h : {-100.0, 0.0, 70.0, 5000.0}) {
        auto p =
            gnss::toGeodetic(gnss::toEcef({radians(lat), radians(lon), h}));
        REQUIRE(p.lat == Approx(radians(lat)).margin(1e-11));
        REQUIRE(p.lon == Approx(radians(lon)).margin(1e-11));
        REQUIRE(p.height == Approx(h).margin(1e-5));
      }
    }
  }
  CHECK(gnss::toEcef({0, 0, 0})[0] == Approx(6378137.0));
  CHECK(gnss::toEcef({kPi / 2, 0, 0})[2] == Approx(6356752.314).margin(1e-3));
}

TEST_CASE("local frame directions", "[geodesy]") {
  gnss::LocalFrame f(radians(52), radians(8));
  CHECK(gnss::dot(f.east, f.north) == Approx(0).margin(1e-15));
  CHECK(gnss::dot(f.east, f.up) == Approx(0).margin(1e-15));
  double az, el;
  f.direction(f.east, az, el);
  CHECK(az == Approx(kPi / 2));
  CHECK(el == Approx(0).margin(1e-12));
  using gnss::operator*;
  f.direction(-1.0 * f.east, az, el);
  CHECK(az == Approx(3 * kPi / 2));
  f.direction(f.up, az, el);
  CHECK(el == Approx(kPi / 2));
}

// --- grid interpolation -----------------------------------------------------

TEST_CASE("a plane is reproduced exactly", "[interpolation]") {
  auto g = grid(1, {{51, 7}, {53, 7}, {52, 10}, {50.5, 9}});
  std::vector<double> v;
  auto plane = [](double lat, double lon) {
    return 3 + 0.5 * (lat - 52) - 0.25 * (lon - 8);
  };
  for (const auto &p : g.chains[0].points)
    v.push_back(plane(gnss::degrees(p.lat), gnss::degrees(p.lon)));
  auto x = osr::interpolate({{&g, &v}}, {radians(50), radians(10), 0});
  REQUIRE(x);
  CHECK(*x == Approx(plane(50, 10)));
}

TEST_CASE("near stations dominate", "[interpolation]") {
  auto g = grid(1, {{52.0, 8.0}, {52.0, 9.0}});
  std::vector<double> v{1, 2};
  // two stations: weighted mean with inverse cubed distances, here 1:3
  auto x = osr::interpolate({{&g, &v}}, {radians(52), radians(8.25), 0});
  CHECK(*x == Approx((27 * 1.0 + 1 * 2.0) / 28));
}

TEST_CASE("on top of a station its value is returned", "[interpolation]") {
  auto g = grid(1, {{51, 7}, {53, 7}, {52, 10}});
  std::vector<double> v{1, 2, 3};
  CHECK(*osr::interpolate({{&g, &v}}, {radians(53), radians(7), 0}) == 2);
}

TEST_CASE("collinear stations give a mean", "[interpolation]") {
  auto g = grid(1, {{52, 7}, {52, 8}, {52, 9}});
  std::vector<double> v{5, 5, 5};
  CHECK(*osr::interpolate({{&g, &v}}, {radians(51), radians(8), 0}) ==
        Approx(5));
}

TEST_CASE("only the grid with the nearest station is used", "[interpolation]") {
  auto near = grid(1, {{52.1, 8}, {53, 7}, {53, 9}});
  auto far = grid(2, {{50, 7}, {50, 9}, {49, 8}});
  std::vector<double> a{1, 1, 1}, b{9, 9, 9};
  gnss::LatLonHeight at{radians(52), radians(8), 0};
  CHECK(*osr::interpolate({{&far, &b}, {&near, &a}}, at) == Approx(1));
  // without values there, nothing is borrowed from the other grid
  std::vector<double> none{NAN, NAN, NAN};
  CHECK_FALSE(osr::interpolate({{&far, &b}, {&near, &none}}, at));
  CHECK_FALSE(osr::interpolate({{&far, &b}, {&near, nullptr}}, at));
}

TEST_CASE("invalid values are left out", "[interpolation]") {
  auto g = grid(1, {{51, 7}, {53, 7}, {52, 10}, {52, 8.1}});
  std::vector<double> v{4, 4, 4, NAN};
  CHECK(*osr::interpolate({{&g, &v}}, {radians(52), radians(8), 0}) ==
        Approx(4));
}

TEST_CASE("nothing without a usable grid", "[interpolation]") {
  auto g = grid(1, {{51, 7}, {53, 7}, {52, 10}});
  std::vector<double> v{1, 2, 3}, shorter{1};
  gnss::LatLonHeight away{radians(40), radians(8), 0};
  CHECK_FALSE(osr::interpolate({{&g, &v}}, away));
  CHECK(osr::interpolate({{&g, &v}}, away, 3e6));
  gnss::LatLonHeight at{radians(52), radians(8), 0};
  CHECK_FALSE(osr::interpolate({}, at));
  CHECK_FALSE(osr::interpolate({{&g, &shorter}}, at));
  CHECK_FALSE(osr::interpolate({{nullptr, &v}}, at));
}

// --- ionosphere -------------------------------------------------------------

TEST_CASE("pierce point in the zenith", "[ionosphere]") {
  Vec3 rcv = onSphere(52, 8);
  auto p = osr::piercePoint(rcv, skyPoint(rcv, 0, 90), 450e3);
  CHECK(p.lat == Approx(radians(52)));
  CHECK(p.lon == Approx(radians(8)));
  CHECK(p.mapping == Approx(1));
}

TEST_CASE("pierce point geometry", "[ionosphere]") {
  Vec3 rcv = onSphere(0, 0);
  double h = 450e3, el = radians(30);
  auto east = osr::piercePoint(rcv, skyPoint(rcv, 90, 30), h);
  // central angle from the triangle centre - receiver - pierce point
  double psi =
      kPi / 2 - el -
      std::asin(osr::kIonoRadius / (osr::kIonoRadius + h) * std::cos(el));
  CHECK(east.lat == Approx(0).margin(1e-12));
  CHECK(east.lon == Approx(psi));
  CHECK(east.mapping == Approx(1 / std::sin(el + psi)));
  CHECK(east.mapping > 1.5);
  auto south = osr::piercePoint(rcv, skyPoint(rcv, 180, 30), h);
  CHECK(south.lat == Approx(-psi));
  CHECK(south.lon == Approx(0).margin(1e-9));
}

TEST_CASE("pierce point beyond the pole", "[ionosphere]") {
  Vec3 rcv = onSphere(88, 10);
  auto p = osr::piercePoint(rcv, skyPoint(rcv, 0, 10), 450e3);
  CHECK(p.lat < radians(88));
  CHECK(std::remainder(p.lon - radians(190), 2 * kPi) ==
        Approx(0).margin(1e-9));
}

TEST_CASE("frequency dependence of the delay", "[ionosphere]") {
  CHECK(osr::ionosphereMetres(1, 1575.42e6) == Approx(0.16237).epsilon(1e-4));
  CHECK(osr::ionosphereMetres(10, 1227.60e6) /
            osr::ionosphereMetres(10, 1575.42e6) ==
        Approx(1.64694).epsilon(1e-5));
}

TEST_CASE("global VTEC constant and first degree terms", "[ionosphere]") {
  ssrz::VtecMeta meta;
  meta.model.ints = {1, 1, 0, 0};
  meta.model.floats = {50400, 450};
  ssrz::Vtec data;
  data.coef = {10};
  Vec3 rcv = onSphere(30, 0), zenith = skyPoint(rcv, 0, 90);
  gnss::GpsTime noon = at(50400);
  CHECK(osr::globalIonosphere(meta, data, rcv, zenith, noon) == Approx(10));

  // order: C00, C10, C11, S11
  meta.model.ints = {4, 1, 1, 1};
  data.coef = {0, 2, 0, 0};
  double sin30 = 0.5, cos30 = std::sqrt(0.75);
  CHECK(osr::globalIonosphere(meta, data, rcv, zenith, noon) ==
        Approx(2 * std::sqrt(3.0) * sin30));
  data.coef = {0, 0, 3, 0};
  CHECK(osr::globalIonosphere(meta, data, rcv, zenith, noon) ==
        Approx(3 * std::sqrt(3.0) * cos30));
  // six hours later the sun fixed longitude has advanced by 90 degrees
  data.coef = {0, 0, 0, 5};
  CHECK(osr::globalIonosphere(meta, data, rcv, zenith, noon) ==
        Approx(0).margin(1e-9));
  CHECK(osr::globalIonosphere(meta, data, rcv, zenith, at(72000)) ==
        Approx(5 * std::sqrt(3.0) * cos30));
}

TEST_CASE("global VTEC second degree normalisation", "[ionosphere]") {
  ssrz::VtecMeta meta;
  meta.model.ints = {9, 1, 2, 2};
  meta.model.floats = {50400, 450};
  Vec3 rcv = onSphere(30, 0), zenith = skyPoint(rcv, 0, 90);
  double s = 0.5, c = std::sqrt(0.75);
  // transmission order: C00 C10 C20 C11 C21 C22 S11 S21 S22
  const double expected[6] = {1,
                              std::sqrt(3.0) * s,
                              std::sqrt(5.0) * (3 * s * s - 1) / 2,
                              std::sqrt(3.0) * c,
                              std::sqrt(5.0 / 3) * 3 * s * c,
                              std::sqrt(5.0 / 12) * 3 * c * c};
  for (int i = 0; i < 6; ++i) {
    ssrz::Vtec data;
    data.coef.assign(9, 0);
    data.coef[i] = 1;
    INFO("coefficient " << i);
    CHECK(osr::globalIonosphere(meta, data, rcv, zenith, at(50400)) ==
          Approx(expected[i]));
  }
}

TEST_CASE("global VTEC without data", "[ionosphere]") {
  ssrz::VtecMeta meta;
  meta.model.ints = {1, 1, 0, 0};
  meta.model.floats = {50400, 450};
  Vec3 rcv = onSphere(30, 0);
  CHECK(osr::globalIonosphere(meta, {}, rcv, skyPoint(rcv, 0, 45), at(0)) == 0);
  ssrz::Vtec invalid;
  invalid.coef = {NAN};
  CHECK(osr::globalIonosphere(meta, invalid, rcv, skyPoint(rcv, 0, 45),
                              at(0)) == 0);
}

TEST_CASE("regional polynomial around its origin", "[ionosphere]") {
  ssrz::RegIonoMeta meta;
  meta.model.ints = {6, 1, 60};
  meta.model.floats = {450, 50, 10, 0};
  Vec3 origin = osr::regionalOrigin(meta);
  CHECK(gnss::toGeodetic(origin).lat == Approx(radians(50)));
  // the satellite stands in the zenith of the origin
  Vec3 sat = skyPoint(origin, 0, 90);
  gnss::GpsTime t = at(0);
  auto value = [&](const std::vector<double> &c, const Vec3 &rcv,
                   double azimuth) {
    return osr::regionalIonosphere(meta, c, rcv, skyPoint(rcv, azimuth, 90),
                                   sat, t, t);
  };
  // receiver at the origin looking up: only the constant term survives
  // (T2(0) = -1 for the second order pure terms)
  CHECK(value({7, 100, 100, 100, 0, 0}, origin, 0) == Approx(7).margin(1e-6));
  CHECK(value({0, 0, 0, 0, 1, 1}, origin, 0) == Approx(-2).margin(1e-6));
  // one degree north and one degree east of it
  double geocentric = gnss::degrees(std::asin(origin[2] / gnss::norm(origin)));
  Vec3 north = onSphere(geocentric + 1, 10), east = onSphere(geocentric, 11);
  double step = 6.37 * radians(1);
  CHECK(value({0, 0, 1}, north, 0) == Approx(step).epsilon(1e-3));
  CHECK(value({0, 1, 0}, north, 0) == Approx(0).margin(1e-6));
  CHECK(value({0, 1, 0}, east, 0) ==
        Approx(step * std::cos(radians(geocentric))).epsilon(1e-3));
}

TEST_CASE("regional origin follows the Sun", "[ionosphere]") {
  ssrz::RegIonoMeta meta;
  meta.model.ints = {3, 1, 60};
  meta.model.floats = {450, 50, 10, 0};
  Vec3 origin = osr::regionalOrigin(meta);
  Vec3 sat = skyPoint(origin, 0, 90);
  Vec3 rcv = origin, zenith = skyPoint(rcv, 0, 90);
  auto east = [&](double seconds) {
    return osr::regionalIonosphere(meta, {0, 1, 0}, rcv, zenith, sat,
                                   at(1000 + seconds), at(1000));
  };
  CHECK(east(0) == Approx(0).margin(1e-6));
  // the origin moves west, the receiver is further east of it
  CHECK(east(30) > 0.005);
  CHECK(east(60) == Approx(2 * east(30)).epsilon(1e-3));
}

TEST_CASE("gridded mapping uses a receiver on the sphere", "[ionosphere]") {
  Vec3 high = onSphere(52, 8, osr::kIonoRadius + 3000);
  Vec3 low = onSphere(52, 8);
  Vec3 sat = skyPoint(low, 0, 20);
  double el = radians(20);
  double expected =
      1 / std::cos(std::asin(osr::kIonoRadius / (osr::kIonoRadius + 400e3) *
                             std::cos(el)));
  CHECK(osr::gridMapping(low, sat) == Approx(expected));
  CHECK(osr::gridMapping(high, sat) == Approx(expected).epsilon(1e-3));
}

// --- troposphere ------------------------------------------------------------

TEST_CASE("geoid grid", "[troposphere]") {
  auto n = [](double lat, double lon) {
    return osr::geoidHeight(radians(lat), radians(lon));
  };
  CHECK(n(50, 10) == Approx(48));
  CHECK(n(60, 20) == Approx(21));
  CHECK(n(40, 0) == Approx(52));
  CHECK(n(55, 10) == Approx(44.5));
  CHECK(n(52.5, 5) == Approx(0.75 * 47.5 + 0.25 * 47 - 0.75).margin(1.0));
  // continuous across a cell border
  CHECK(n(49.9999999, 9.9999999) == Approx(n(50.0000001, 10.0000001)));
  // outside the table a global model answers
  CHECK(n(0, -150) != 0);
  CHECK(std::fabs(n(0, -150)) < 110);
}

TEST_CASE("model zenith delays", "[troposphere]") {
  gnss::LatLonHeight germany{radians(50), radians(10), 200};
  auto z = osr::modelZenithDelay(germany, at(59586));
  // values reported by the reference converter for this place and day
  CHECK(z.dry == Approx(2.267552).margin(2e-4));
  CHECK(z.wet == Approx(0.060802).margin(1e-4));
  germany.height = 1200;
  auto up = osr::modelZenithDelay(germany, at(59586));
  CHECK(up.dry == Approx(1.998264).margin(2e-4));
  CHECK(up.wet == Approx(0.041758).margin(1e-4));
}

TEST_CASE("seasons and hemispheres", "[troposphere]") {
  // day 28 and day 211 of 2026 in GPS time
  gnss::GpsTime winter = gnss::GpsTime::fromWeekTow(2403, 3 * 86400.0);
  gnss::GpsTime summer = winter.plus(183 * 86400.0);
  gnss::LatLonHeight north{radians(52), 0, 0}, south{radians(-52), 0, 0};
  CHECK(osr::modelZenithDelay(north, summer).wet >
        1.5 * osr::modelZenithDelay(north, winter).wet);
  CHECK(osr::modelZenithDelay(south, summer).wet <
        osr::modelZenithDelay(south, winter).wet);
  // latitudes outside the table are clamped
  auto polar = osr::modelZenithDelay({radians(85), 0, 0}, winter);
  CHECK(polar.dry == Approx(2.3).margin(0.1));
  CHECK(osr::modelZenithDelay({0, 0, 0}, winter).wet > 0.2);
}

TEST_CASE("mapping function", "[troposphere]") {
  gnss::LatLonHeight at_{radians(52), radians(8), 70};
  auto zenith = osr::mappingFunction(at_, kPi / 2, at(0));
  CHECK(zenith.dry == Approx(1).margin(1e-6));
  CHECK(zenith.wet == Approx(1).margin(1e-6));
  auto low = osr::mappingFunction(at_, radians(10), at(0));
  CHECK(low.dry == Approx(5.55).margin(0.1));
  CHECK(low.wet > low.dry);
}

TEST_CASE("regional troposphere polynomial", "[troposphere]") {
  ssrz::TropoRegionMeta meta;
  meta.lat = 50;
  meta.lon = 10;
  meta.height = 200;
  meta.horizontalScale = 700e3;
  meta.verticalScale = 2000;
  meta.coef[ssrz::DRY].maxHorizontal = 0;
  meta.coef[ssrz::WET].maxHorizontal = 1;
  meta.coef[ssrz::WET].maxVertical = 1;
  ssrz::RegionTropo data;
  data.coef[ssrz::DRY] = {0.02};
  // k = 0: a00, a01, a10 and the same for k = 1; (latitude, longitude)
  data.coef[ssrz::WET] = {0.1, 0.2, 0.3, 0.4, 0, NAN};
  gnss::LatLonHeight p{radians(51), radians(11), 1200};
  auto s = osr::regionalScales(meta, data, p);
  double x = radians(1) * 6378135.0 / 700e3;
  double y = radians(1) * std::cos(radians(50)) * 6378135.0 / 700e3;
  double z = 0.5;
  CHECK(s[ssrz::DRY] == Approx(0.02));
  CHECK(s[ssrz::WET] == Approx(0.1 + 0.2 * y + 0.3 * x + 0.4 * z));
  CHECK(s[ssrz::TOTAL] == 0);
}

// --- storage and evaluation -------------------------------------------------

namespace {

struct Scene {
  osr::CorrectionStore store;
  ssrz::Metadata meta;
  ssrz::Grid g = grid(3, {{51, 7}, {53, 7}, {52, 10}});
  osr::GridLookup lookup = [this](int id) { return id == 3 ? &g : nullptr; };
  Scene() {
    store.setReference(at(59400));
    ssrz::VtecMeta v;
    v.model.ints = {1, 1, 0, 0};
    v.model.floats = {50400, 450};
    meta.vtec = v;
    ssrz::RegTropoMeta rt;
    ssrz::TropoRegionMeta region;
    region.id = 1;
    region.lat = 52;
    region.lon = 8;
    region.horizontalScale = 700e3;
    region.verticalScale = 2000;
    rt.regions = {region};
    meta.regTropo = rt;
    g.iod = 2;
  }
  void add(const ssrz::Message &m) { store.add(m, meta, lookup); }
  ssrz::GridIono gridIono(int tag, int iod = 2) {
    return {tag, 3, iod, {{{ssrz::GPS, 5}, {1, 1, 1}}}};
  }
  osr::SatelliteState state() {
    osr::SatelliteState s;
    Vec3 rcv = receiver();
    s.seen = skyPoint(rcv, 0, 90);
    s.elevation = kPi / 2;
    return s;
  }
  static Vec3 receiver() {
    return gnss::toEcef({radians(52), radians(8), 100});
  }
};

} // namespace

TEST_CASE("atmosphere sets collect one interval", "[store][atmosphere]") {
  Scene s;
  s.add(ssrz::Vtec{150, {3}});
  s.add(ssrz::RegIono{150, {{{ssrz::GPS, 5}, {1, 2, 3}}}});
  s.add(s.gridIono(150));
  s.add(ssrz::GridTropo{150, 3, 2, {{ssrz::WET, {0.1, 0.1, 0.1}}}});
  s.add(ssrz::RegTropo{150, {{1, {}, {}}}});
  s.add(ssrz::Vtec{180, {4}});
  const osr::AtmosphereSet *a = s.store.atmosphere(at(59550));
  REQUIRE(a);
  CHECK(a->vtec->coef == std::vector<double>{3});
  CHECK(a->regionalIono.count({ssrz::GPS, 5}));
  REQUIRE(a->grids.count(3));
  CHECK(a->grids.at(3).grid->iod == 2);
  CHECK(a->grids.at(3).iono.count({ssrz::GPS, 5}));
  CHECK(a->grids.at(3).tropo.count(ssrz::WET));
  CHECK(a->regionalTropo);
  CHECK(s.store.atmosphere(at(59580))->vtec->coef[0] == 4);
  CHECK_FALSE(s.store.atmosphere(at(59610)));
}

TEST_CASE("gridded values need their grid", "[store][atmosphere]") {
  Scene s;
  s.add(s.gridIono(150, 1)); // other IOD
  s.add(ssrz::GridTropo{150, 9, 0, {}});
  s.store.add(s.gridIono(150), s.meta); // no lookup
  CHECK_FALSE(s.store.atmosphere(at(59550)));
}

TEST_CASE("a set keeps the grid it was computed for", "[store][atmosphere]") {
  Scene s;
  s.add(s.gridIono(150));
  s.g.iod = 3;
  s.g.chains[0].points[0].lat = radians(48);
  s.add(s.gridIono(180, 3));
  CHECK(s.store.atmosphere(at(59550))->grids.at(3).grid->iod == 2);
  CHECK(s.store.atmosphere(at(59580))->grids.at(3).grid->iod == 3);
}

TEST_CASE("a set whose grid values are all invalid is not complete",
          "[store][atmosphere]") {
  Scene s;
  s.meta.gridIono = ssrz::GridIonoMeta{};
  const double invalid = std::nan("");
  const gnss::LatLonHeight here{radians(52), radians(8), 100};
  for (int tag : {150, 180}) {
    s.add(ssrz::Vtec{tag, {3}});
    s.add(ssrz::RegTropo{tag, {{1, {}, {}}}});
  }
  s.add(s.gridIono(150));
  s.add(ssrz::GridIono{
      180, 3, 2, {{{ssrz::GPS, 5}, {invalid, invalid, invalid}}}});
  const ssrz::SatId sat{ssrz::GPS, 5};
  CHECK(s.store.complete(*s.store.atmosphere(at(59550)), sat, here));
  osr::GridFailure why = osr::GridFailure::None;
  CHECK_FALSE(
      s.store.complete(*s.store.atmosphere(at(59580)), sat, here, &why));
  CHECK(why == osr::GridFailure::AllInvalid);
}

TEST_CASE("grid interpolation says why it has no value", "[grid]") {
  ssrz::Grid g = grid(3, {{51, 7}, {53, 7}, {52, 10}});
  const gnss::LatLonHeight here{radians(52), radians(8), 100};
  osr::GridFailure why;
  std::vector<double> good{1, 1, 1}, bad{std::nan(""), std::nan(""), 2},
      invalid{std::nan(""), std::nan(""), std::nan("")}, shorter{1, 1};
  CHECK(osr::interpolate({{&g, &good}}, here, osr::kMaxStationDistance, &why));
  CHECK(why == osr::GridFailure::None);
  CHECK_FALSE(osr::interpolate({}, here, osr::kMaxStationDistance, &why));
  CHECK(why == osr::GridFailure::NoStation);
  CHECK_FALSE(
      osr::interpolate({{&g, nullptr}}, here, osr::kMaxStationDistance, &why));
  CHECK(why == osr::GridFailure::NoValues);
  CHECK_FALSE(
      osr::interpolate({{&g, &shorter}}, here, osr::kMaxStationDistance, &why));
  CHECK(why == osr::GridFailure::WrongSize);
  CHECK_FALSE(
      osr::interpolate({{&g, &invalid}}, here, osr::kMaxStationDistance, &why));
  CHECK(why == osr::GridFailure::AllInvalid);
  CHECK(osr::interpolate({{&g, &bad}}, here));
  CHECK(std::string(osr::describe(why)).size() > 0);
}

TEST_CASE("old atmosphere sets are dropped", "[store][atmosphere]") {
  Scene s;
  for (int i = 0; i < 40; ++i) {
    s.store.setReference(at(59400 + 30 * i));
    s.add(ssrz::Vtec{(30 * i) % 900, {double(i)}});
  }
  CHECK_FALSE(s.store.atmosphere(at(59400)));
  CHECK(s.store.atmosphere(at(59400 + 30 * 39)));
  CHECK(s.store.atmosphere(at(59400 + 30 * 29)));
  CHECK_FALSE(s.store.atmosphere(at(59400 + 30 * 28)));
  // a message older than the history still gets its set
  s.store.setReference(at(59550));
  s.add(ssrz::Vtec{150, {7}});
  CHECK(s.store.atmosphere(at(59550))->vtec->coef[0] == 7);
}

TEST_CASE("troposphere with corrections", "[atmosphere]") {
  Scene s;
  ssrz::RegionTropo region;
  region.id = 1;
  region.coef[ssrz::DRY] = {0.01};
  s.meta.regTropo->regions[0].coef[ssrz::DRY].maxHorizontal = 0;
  s.add(ssrz::RegTropo{150, {region}});
  s.add(ssrz::GridTropo{150, 3, 2, {{ssrz::WET, {0.5, 0.5, 0.5}}}});
  auto model = osr::troposphere(nullptr, s.state(), s.receiver(), at(59560));
  CHECK_FALSE(model.hasRegional);
  CHECK_FALSE(model.hasGridded);
  CHECK(model.total() == model.slantDry + model.slantWet);
  auto full = osr::troposphere(s.store.atmosphere(at(59550)), s.state(),
                               s.receiver(), at(59560));
  CHECK(full.hasRegional);
  CHECK(full.hasGridded);
  CHECK(full.regional == Approx(0.01 * model.slantDry));
  CHECK(full.gridded == Approx(0.5 * model.slantWet));
  CHECK(full.total() == Approx(model.total() + full.regional + full.gridded));
}

TEST_CASE("ionosphere stages are optional", "[atmosphere]") {
  Scene s;
  eph::EphemerisStore ephemerides;
  ephemerides.add(rtcm1019(Kepler{}), at(7000));
  const eph::Ephemeris &e = *ephemerides.find({ssrz::GPS, 5}, 17, 8);
  osr::LowRateEntry low;
  low.data.sat = {ssrz::GPS, 5};
  low.data.clock = {0};
  low.data.orbit = {0, 0, 0};

  s.add(ssrz::Vtec{150, {10}});
  const osr::AtmosphereSet *set = s.store.atmosphere(at(59550));
  auto only = osr::ionosphere(*set, s.state(), e, low, s.receiver(), at(59560));
  REQUIRE(only.global);
  CHECK(*only.global == Approx(10).epsilon(1e-3));
  CHECK_FALSE(only.regional);
  CHECK_FALSE(only.gridded);

  s.add(s.gridIono(150));
  set = s.store.atmosphere(at(59550));
  auto both = osr::ionosphere(*set, s.state(), e, low, s.receiver(), at(59560));
  REQUIRE(both.gridded);
  CHECK(*both.gridded == Approx(1).epsilon(1e-3));
  CHECK(both.total() == Approx(*both.global + *both.gridded));
  // another satellite has no gridded values
  low.data.sat = {ssrz::GPS, 6};
  CHECK_FALSE(osr::ionosphere(*set, s.state(), e, low, s.receiver(), at(59560))
                  .gridded);
}
