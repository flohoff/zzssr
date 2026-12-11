/// SSRZ to SPARTN: the generator, from a decoded stream to frames.

#include "convert/converter.hpp"
#include "spartn/frame.hpp"
#include "spartn/generator.hpp"
#include "spartn_decode.hpp"
#include "ssrz/signals.hpp"
#include "support_eph.hpp"

using namespace testing;
using Catch::Approx;
using gnss::radians;

namespace {

/// One GPS satellite straight above (0 N, 0 E) with the corrections of a
/// service, all zero except a global ionosphere of 10 TECU.
struct Scene {
  convert::DatumTransform identity;
  convert::ConverterOptions options;
  convert::Converter converter;
  Kepler k;
  io::GgaFix fix;

  static convert::ConverterOptions stationHere() {
    convert::ConverterOptions o;
    o.stationOffset = 0;
    return o;
  }

  Scene() : converter(identity, stationHere()) {
    k.omega0 = std::remainder(kEarthRate * 7200 / M_PI, 2.0);
    converter.input(rtcm1019(k));
    converter.input(zm011({{{ssrz::GPS, {5}}}}, {{{ssrz::GPS, {5}}}}));
    converter.input(zm012(0, {lowRateMeta({}), vtecMeta()}));
    BitWriter tag = message(9);
    tag.pc(6, 2, 1).u(2447, 12).u(7190, 20);
    converter.input(tag.bytes());
    BitWriter low = message(2);
    low.u(0, 2).flag(false).u(0, 10).flag(true).flags({1});
    low.u(k.iod, 8).block({0}).block({0}).block({0}).block({0});
    low.block({0, 0});
    for (int i = 0; i < 3; ++i)
      low.flag(true).u(0, 16).pc(0, 1);
    converter.input(low.bytes());
    BitWriter vtec = message(6);
    vtec.u(0, 10).flag(true).pc(0, 3, 1).rice(100000, 10, true);
    converter.input(vtec.bytes());
    fix.quality = 4;
    fix.position = {0, 0, 0};
    fix.timeOfDay = 7200 - 18 + 1;
  }
};

/// All frames of a byte string.
std::vector<spartn::Frame> frames(const std::vector<uint8_t> &bytes) {
  std::vector<spartn::Frame> all;
  size_t at = 0;
  while (at < bytes.size()) {
    spartn::Frame f;
    size_t n = spartn::decodeFrame(bytes.data() + at, bytes.size() - at, f);
    REQUIRE(n > 0);
    all.push_back(f);
    at += n;
  }
  return all;
}

} // namespace

TEST_CASE("an epoch becomes area, atmosphere and OCB messages",
          "[spartn][generator]") {
  Scene s;
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  REQUIRE(epoch->observations.size() == 1);

  spartn::GeneratorOptions grid;
  grid.grid = true;
  grid.gradient = false;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(),
                      grid);
  std::vector<uint8_t> bytes = g.epoch(*epoch, s.fix.position);
  std::vector<spartn::Frame> all = frames(bytes);
  REQUIRE(all.size() == 3);
  CHECK(g.stats().satellites[0] == 1);
  CHECK(g.stats().atmosphere);
  CHECK(g.stats().bytes == bytes.size());

  // every frame is stamped with the epoch time
  for (const spartn::Frame &f : all)
    CHECK(spartn::kTimeTagOrigin + f.timeTag == epoch->time.sec);

  // the area is centred on the rover and has the options' size
  REQUIRE(all[0].type == spartn::kAreaDefinition);
  spartn::Gad gad = spartn_test::decodeGad(all[0].payload);
  REQUIRE(gad.areas.size() == 1);
  const spartn::Area &area = gad.areas[0];
  CHECK(area.latitudeCount == 5);
  CHECK(area.longitudeCount == 5);
  CHECK(area.latitude == Approx(0.4).margin(0.051));
  CHECK(area.longitude == Approx(-0.4).margin(0.051));
  CHECK(area.latitudeSpacing == Approx(0.2));

  // atmosphere: the satellite is overhead everywhere in the area
  REQUIRE(all[1].type == spartn::kAtmosphere);
  CHECK(all[1].subtype == static_cast<int>(spartn::System::GPS));
  spartn::Hpac hpac =
      spartn_test::decodeHpac(spartn::System::GPS, all[1].payload);
  REQUIRE(hpac.areas.size() == 1);
  CHECK(hpac.aiou == gad.aiou);
  const spartn::HpacArea &atmosphere = hpac.areas[0];
  CHECK(atmosphere.id == area.id);
  CHECK(atmosphere.nodes == 25);
  REQUIRE(atmosphere.ionosphere);
  REQUIRE(atmosphere.ionosphere->size() == 1);
  const spartn::IonosphereSatellite &iono = (*atmosphere.ionosphere)[0];
  CHECK(iono.id == 5);
  CHECK(iono.constant == Approx(10).margin(0.1));
  REQUIRE(iono.residual.size() == 25);
  for (double r : iono.residual)
    CHECK(std::fabs(r) < 0.1);
  REQUIRE(atmosphere.troposphere);
  CHECK(atmosphere.troposphere->averageHydrostatic == Approx(2.3).margin(0.1));
  // the model's wet delay, no corrections
  CHECK(atmosphere.troposphere->constant > 0.0);
  CHECK(atmosphere.troposphere->constant < 0.5);
  REQUIRE(atmosphere.troposphere->residual.size() == 25);

  // orbit, clock, bias
  REQUIRE(all[2].type == spartn::kOrbitClockBias);
  spartn::Ocb ocb = spartn_test::decodeOcb(spartn::System::GPS, all[2].payload);
  CHECK(ocb.endOfSet);
  REQUIRE(ocb.satellites.size() == 1);
  const spartn::OcbSatellite &sat = ocb.satellites[0];
  CHECK(sat.id == 5);
  CHECK(sat.iode == (s.k.iod & 0xFF));
  CHECK(sat.radial == Approx(0).margin(0.002));
  CHECK(sat.clockCorrection == Approx(0).margin(0.002));
  // the three signals of the service: L1 C/A, L2 and L5 are all known to
  // SPARTN
  CHECK(sat.phase.size() == 3);
  CHECK(sat.code.size() == 3);
  CHECK(sat.phase.at(0).type == 0);
}

TEST_CASE("the default atmosphere is a plane without a grid",
          "[spartn][generator]") {
  Scene s;
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides());
  std::vector<spartn::Frame> all = frames(g.epoch(*epoch, s.fix.position));
  REQUIRE(all.size() == 3);
  spartn::Hpac hpac =
      spartn_test::decodeHpac(spartn::System::GPS, all[1].payload);
  REQUIRE(hpac.areas.size() == 1);
  CHECK(hpac.areas[0].nodes == 0);
  REQUIRE(hpac.areas[0].ionosphere);
  const spartn::IonosphereSatellite &iono = (*hpac.areas[0].ionosphere)[0];
  CHECK(iono.gradient);
  CHECK(iono.constant == Approx(10).margin(0.1));
  CHECK(iono.gradientLat == Approx(0).margin(0.05));
  CHECK(iono.gradientLon == Approx(0).margin(0.05));
  CHECK(iono.residual.empty());
  REQUIRE(hpac.areas[0].troposphere);
  CHECK(hpac.areas[0].troposphere->gradient);
  CHECK(hpac.areas[0].troposphere->residual.empty());
}

TEST_CASE("the atmosphere is sent now and then, OCB every epoch",
          "[spartn][generator]") {
  Scene s;
  spartn::GeneratorOptions o;
  o.atmosphereInterval = 10;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(), o);
  auto first = s.converter.rover(s.fix);
  REQUIRE(first);
  CHECK(frames(g.epoch(*first, s.fix.position)).size() == 3);
  for (int i = 1; i < 12; ++i) {
    s.fix.timeOfDay += 1;
    auto epoch = s.converter.rover(s.fix);
    REQUIRE(epoch);
    auto f = frames(g.epoch(*epoch, s.fix.position));
    if (i == 10) {
      REQUIRE(f.size() == 3);
      CHECK(f[0].type == spartn::kAreaDefinition);
    } else {
      REQUIRE(f.size() == 1);
      CHECK(f[0].type == spartn::kOrbitClockBias);
    }
  }
}

TEST_CASE("the area stays while the rover is inside, then moves",
          "[spartn][generator]") {
  Scene s;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides());
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  g.epoch(*epoch, s.fix.position);
  REQUIRE(g.area());
  spartn::Area before = *g.area();

  // a little away: same area
  s.fix.timeOfDay += 1;
  s.fix.position.lat = radians(0.1);
  epoch = s.converter.rover(s.fix);
  g.epoch(*epoch, s.fix.position);
  CHECK(g.area()->latitude == before.latitude);

  // beyond the safe margin but too soon for a new area
  s.fix.timeOfDay += 1;
  s.fix.position.lat = radians(0.3);
  epoch = s.converter.rover(s.fix);
  g.epoch(*epoch, s.fix.position);
  CHECK(g.area()->latitude == before.latitude);

  // a new area once the change is allowed again
  s.fix.timeOfDay += 40;
  epoch = s.converter.rover(s.fix);
  g.epoch(*epoch, s.fix.position);
  CHECK(g.area()->latitude == Approx(before.latitude + 0.3).margin(0.06));
  s.fix.timeOfDay += 1;
  epoch = s.converter.rover(s.fix);
  auto f = frames(g.epoch(*epoch, s.fix.position));
  REQUIRE(f.size() == 1); // OCB only, the atmosphere is not due yet
}

TEST_CASE("nothing is sent without satellites", "[spartn][generator]") {
  Scene s;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides());
  convert::Epoch empty;
  empty.time = gnss::GpsTime::fromWeekTow(2447, 7200);
  CHECK(g.epoch(empty, s.fix.position).empty());
  CHECK_FALSE(g.area());
}

TEST_CASE("only GPS, GLONASS, Galileo and BeiDou are sent", "[spartn][generator]") {
  Scene s;
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  // pretend the epoch holds satellites without corrections
  convert::SatelliteObservation glonass{}, qzss{};
  glonass.sat = {ssrz::GLO, 3};
  qzss.sat = {ssrz::QZS, 1};
  epoch->observations = {glonass, qzss};
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides());
  CHECK(g.epoch(*epoch, s.fix.position).empty());
}

TEST_CASE("credited continuity is only given at the start",
          "[spartn][generator]") {
  for (double credit : {0.0, 320.0}) {
    Scene s;
    spartn::GeneratorOptions o;
    o.initialContinuity = credit;
    spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(),
                        o);
    auto epoch = s.converter.rover(s.fix);
    REQUIRE(epoch);
    auto all = frames(g.epoch(*epoch, s.fix.position));
    spartn::Ocb ocb =
        spartn_test::decodeOcb(spartn::System::GPS, all.back().payload);
    REQUIRE(ocb.satellites.size() == 1);
    const spartn::OcbSatellite &sat = ocb.satellites[0];
    int expected = credit > 0 ? 7 : 0;
    CHECK(sat.continuity == expected);
    CHECK(sat.iodeContinuity == expected);
    REQUIRE(!sat.phase.empty());
    for (const spartn::PhaseBias &p : sat.phase)
      CHECK(p.continuity == expected);
  }
}

TEST_CASE("the issue numbers given are listed", "[spartn][generator]") {
  Scene s;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides());
  CHECK(g.issued().empty());
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  auto all = frames(g.epoch(*epoch, s.fix.position));
  spartn::Ocb ocb =
      spartn_test::decodeOcb(spartn::System::GPS, all.back().payload);
  REQUIRE(ocb.satellites.size() == 1);
  auto issued = g.issued();
  REQUIRE(issued.size() == 1);
  CHECK(issued[0].second == ocb.satellites[0].iode);
}

TEST_CASE("the messages of an epoch name the same solution and area",
          "[spartn][generator]") {
  Scene s;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides());
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  auto all = frames(g.epoch(*epoch, s.fix.position));
  std::optional<spartn::Gad> gad;
  std::vector<spartn::Hpac> hpac;
  std::vector<spartn::Ocb> ocb;
  for (const spartn::Frame &f : all) {
    if (f.type == spartn::kAreaDefinition)
      gad = spartn_test::decodeGad(f.payload);
    else if (f.type == spartn::kAtmosphere)
      hpac.push_back(spartn_test::decodeHpac(
          static_cast<spartn::System>(f.subtype), f.payload));
    else if (f.type == spartn::kOrbitClockBias)
      ocb.push_back(spartn_test::decodeOcb(
          static_cast<spartn::System>(f.subtype), f.payload));
  }
  // the area is defined before it is used, in the same solution
  REQUIRE(gad);
  REQUIRE(!gad->areas.empty());
  REQUIRE(!hpac.empty());
  REQUIRE(!ocb.empty());
  for (const spartn::Hpac &h : hpac) {
    CHECK(h.siou == gad->siou);
    CHECK(h.aiou == gad->aiou);
    for (const spartn::HpacArea &a : h.areas) {
      bool defined = false;
      for (const spartn::Area &d : gad->areas)
        defined = defined || d.id == a.id;
      CHECK(defined);
    }
  }
  for (const spartn::Ocb &o : ocb)
    CHECK(o.siou == gad->siou);
  // the area contains the rover
  const spartn::Area &a = gad->areas[0];
  double lat = gnss::degrees(s.fix.position.lat);
  double lon = gnss::degrees(s.fix.position.lon);
  CHECK(lat <= a.latitude);
  CHECK(lat >= a.latitude - (a.latitudeCount - 1) * a.latitudeSpacing);
  CHECK(lon >= a.longitude);
  CHECK(lon <= a.longitude + (a.longitudeCount - 1) * a.longitudeSpacing);
}

TEST_CASE("the identifiers are those asked for", "[spartn][generator]") {
  Scene s;
  spartn::GeneratorOptions o;
  o.siou = 258;
  o.areaId = 5;
  o.aiou = 1;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(), o);
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  for (const spartn::Frame &f : frames(g.epoch(*epoch, s.fix.position))) {
    if (f.type == spartn::kAreaDefinition) {
      spartn::Gad gad = spartn_test::decodeGad(f.payload);
      CHECK(gad.siou == 258);
      CHECK(gad.aiou == 1);
      REQUIRE(gad.areas.size() == 1);
      CHECK(gad.areas[0].id == 5);
    }
  }
}

TEST_CASE("test options: zero corrections and no atmosphere",
          "[spartn][generator]") {
  Scene s;
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);

  spartn::GeneratorOptions plain;
  spartn::Generator real(s.converter.corrections(), s.converter.ephemerides(),
                         plain);
  auto reference = frames(real.epoch(*epoch, s.fix.position));
  spartn::Ocb normal =
      spartn_test::decodeOcb(spartn::System::GPS, reference.back().payload);
  REQUIRE(normal.satellites.size() == 1);

  spartn::GeneratorOptions o;
  o.zero = true;
  o.atmosphere = false;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(), o);
  auto all = frames(g.epoch(*epoch, s.fix.position));
  // only orbit, clock and bias messages
  for (const spartn::Frame &f : all)
    CHECK(f.type == spartn::kOrbitClockBias);
  spartn::Ocb ocb =
      spartn_test::decodeOcb(spartn::System::GPS, all.back().payload);
  REQUIRE(ocb.satellites.size() == 1);
  const spartn::OcbSatellite &z = ocb.satellites[0], &n = normal.satellites[0];
  // the same satellite with the same masks and issue numbers, no values
  CHECK(z.id == n.id);
  CHECK(z.iode == n.iode);
  CHECK(z.phase.size() == n.phase.size());
  CHECK(z.code.size() == n.code.size());
  CHECK(z.radial == 0);
  CHECK(z.along == 0);
  CHECK(z.cross == 0);
  CHECK(z.clockCorrection == 0);
  for (const spartn::PhaseBias &b : z.phase)
    CHECK(b.value == 0);
  for (const spartn::CodeBias &b : z.code)
    CHECK(b.value == 0);
}

TEST_CASE("test options: one part of the atmosphere left out",
          "[spartn][generator]") {
  for (bool leaveIonosphere : {true, false}) {
    Scene s;
    spartn::GeneratorOptions o;
    o.ionosphere = !leaveIonosphere;
    o.troposphere = leaveIonosphere;
    spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(),
                        o);
    auto epoch = s.converter.rover(s.fix);
    REQUIRE(epoch);
    bool seen = false;
    for (const spartn::Frame &f : frames(g.epoch(*epoch, s.fix.position))) {
      if (f.type != spartn::kAtmosphere)
        continue;
      spartn::Hpac h = spartn_test::decodeHpac(
          static_cast<spartn::System>(f.subtype), f.payload);
      REQUIRE(h.areas.size() == 1);
      CHECK(h.areas[0].troposphere.has_value() == leaveIonosphere);
      CHECK(h.areas[0].ionosphere.has_value() == !leaveIonosphere);
      seen = true;
    }
    CHECK(seen);
  }
}

TEST_CASE("test options: area definition and atmosphere apart",
          "[spartn][generator]") {
  struct Case {
    bool gad, hpac, empty;
    bool expectGad, expectHpac, expectContent;
  };
  const Case cases[] = {{true, false, false, true, false, false}, // GAD only
                        {false, true, false, false, true, true},  // no GAD
                        {true, true, true, true, true, false},    // empty
                        {true, true, false, true, true, true}};   // normal
  for (const Case &c : cases) {
    Scene s;
    spartn::GeneratorOptions o;
    o.gad = c.gad;
    o.hpac = c.hpac;
    o.emptyHpac = c.empty;
    spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(),
                        o);
    auto epoch = s.converter.rover(s.fix);
    REQUIRE(epoch);
    bool gad = false, hpac = false, content = false;
    for (const spartn::Frame &f : frames(g.epoch(*epoch, s.fix.position))) {
      if (f.type == spartn::kAreaDefinition)
        gad = true;
      if (f.type == spartn::kAtmosphere) {
        hpac = true;
        spartn::Hpac h = spartn_test::decodeHpac(
            static_cast<spartn::System>(f.subtype), f.payload);
        REQUIRE(h.areas.size() == 1);
        content = h.areas[0].troposphere || h.areas[0].ionosphere;
      }
    }
    CHECK(gad == c.expectGad);
    CHECK(hpac == c.expectHpac);
    if (hpac)
      CHECK(content == c.expectContent);
  }
}

TEST_CASE("the atmosphere interval is kept", "[spartn][generator]") {
  for (double interval : {10.0, 0.0}) {
    Scene s;
    spartn::GeneratorOptions o;
    o.atmosphereInterval = interval;
    spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(),
                        o);
    auto epoch = s.converter.rover(s.fix);
    REQUIRE(epoch);
    auto count = [&] {
      int gads = 0;
      for (const spartn::Frame &f : frames(g.epoch(*epoch, s.fix.position)))
        gads += f.type == spartn::kAreaDefinition;
      return gads;
    };
    CHECK(count() == 1);
    // the same epoch again: only a zero interval sends the area again
    CHECK(count() == (interval == 0 ? 1 : 0));
  }
}

TEST_CASE("area and atmosphere can be stamped earlier", "[spartn][generator]") {
  Scene s;
  spartn::GeneratorOptions o;
  o.atmosphereLag = 5;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(), o);
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  uint32_t orbit = 0, area = 0, atmosphere = 0;
  for (const spartn::Frame &f : frames(g.epoch(*epoch, s.fix.position))) {
    if (f.type == spartn::kOrbitClockBias)
      orbit = f.timeTag;
    else if (f.type == spartn::kAreaDefinition)
      area = f.timeTag;
    else if (f.type == spartn::kAtmosphere)
      atmosphere = f.timeTag;
  }
  REQUIRE(orbit);
  CHECK(area == orbit - 5);
  CHECK(atmosphere == orbit - 5);
}

TEST_CASE("a small area with constant polynomials", "[spartn][generator]") {
  Scene s;
  spartn::GeneratorOptions o;
  o.nodes = 2;
  o.spacing = 1.0;
  o.gradient = false;
  spartn::Generator g(s.converter.corrections(), s.converter.ephemerides(), o);
  auto epoch = s.converter.rover(s.fix);
  REQUIRE(epoch);
  bool atmosphere = false;
  std::optional<spartn::Gad> gad;
  for (const spartn::Frame &f : frames(g.epoch(*epoch, s.fix.position))) {
    if (f.type == spartn::kAreaDefinition)
      gad = spartn_test::decodeGad(f.payload);
    if (f.type == spartn::kAtmosphere) {
      spartn::Hpac h = spartn_test::decodeHpac(
          static_cast<spartn::System>(f.subtype), f.payload);
      REQUIRE(h.areas.size() == 1);
      REQUIRE(h.areas[0].troposphere);
      CHECK(!h.areas[0].troposphere->gradient);
      atmosphere = true;
    }
  }
  CHECK(atmosphere);
  REQUIRE(gad);
  REQUIRE(gad->areas.size() == 1);
  const spartn::Area &a = gad->areas[0];
  CHECK(a.latitudeCount == 2);
  CHECK(a.longitudeSpacing == Approx(1.0));
  // the rover is in it, and the area stays for the next epochs
  double lat = gnss::degrees(s.fix.position.lat);
  CHECK(lat <= a.latitude);
  CHECK(lat >= a.latitude - 1.0);
  CHECK(frames(g.epoch(*epoch, s.fix.position)).size() >= 1);
}
