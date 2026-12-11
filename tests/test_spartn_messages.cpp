/// SPARTN message encoding.

#include "spartn/debug.hpp"
#include "spartn/frame.hpp"
#include "spartn/messages.hpp"
#include "spartn_decode.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace spartn;
using Catch::Approx;

namespace {

size_t bytesFor(size_t bits) { return (bits + 7) / 8; }

OcbSatellite satellite(int id, int phases, int codes) {
  OcbSatellite s;
  s.id = id;
  s.continuity = 5;
  s.iode = 100 + id;
  s.radial = -0.123;
  s.along = 0.456;
  s.cross = 1.5;
  s.iodeContinuity = 7;
  s.clockCorrection = -2.222;
  s.ure = 3;
  for (int i = 0; i < phases; ++i)
    s.phase.push_back({i, true, 2 + i, 0.5 * i - 0.37});
  for (int i = 0; i < codes; ++i)
    s.code.push_back({i, 0.3 * i - 0.44});
  return s;
}

} // namespace

TEST_CASE("an OCB message is read back", "[spartn]") {
  Ocb m;
  m.system = System::GPS;
  m.siou = 300;
  m.endOfSet = true;
  m.satellites = {satellite(3, 2, 2), satellite(17, 4, 3), satellite(32, 0, 1)};
  Ocb d = spartn_test::decodeOcb(System::GPS, encode(m));
  REQUIRE(d.satellites.size() == 3);
  CHECK(d.siou == 300);
  CHECK(d.endOfSet);
  CHECK(d.itrf);
  for (size_t i = 0; i < 3; ++i) {
    const OcbSatellite &a = m.satellites[i], &b = d.satellites[i];
    CHECK(b.id == a.id);
    CHECK(b.iode == a.iode);
    CHECK(b.continuity == 5);
    CHECK(b.radial == Approx(a.radial).margin(0.00101));
    CHECK(b.along == Approx(a.along).margin(0.00101));
    CHECK(b.cross == Approx(a.cross).margin(0.00101));
    CHECK(b.clockCorrection == Approx(a.clockCorrection).margin(0.00101));
    CHECK(b.iodeContinuity == 7);
    CHECK(b.ure == 3);
    REQUIRE(b.phase.size() == a.phase.size());
    for (size_t k = 0; k < a.phase.size(); ++k) {
      CHECK(b.phase[k].type == a.phase[k].type);
      CHECK(b.phase[k].continuity == a.phase[k].continuity);
      CHECK(b.phase[k].fixed);
      CHECK(b.phase[k].value == Approx(a.phase[k].value).margin(0.00101));
    }
    REQUIRE(b.code.size() == a.code.size());
    for (size_t k = 0; k < a.code.size(); ++k) {
      CHECK(b.code[k].type == a.code[k].type);
      CHECK(b.code[k].value == Approx(a.code[k].value).margin(0.0101));
    }
  }
}

TEST_CASE("an OCB message has the size the format gives", "[spartn]") {
  // header 15 + mask size, per satellite 7 + (iode + 42) + 20 + biases
  Ocb m;
  m.system = System::GPS;
  m.satellites = {satellite(3, 2, 2), satellite(17, 4, 3)};
  size_t bits = 15 + (2 + 32);
  bits += 7 + (8 + 42) + 20 + (7 + 2 * 18 + 7 + 2 * 11);
  bits += 7 + (8 + 42) + 20 + (7 + 4 * 18 + 7 + 3 * 11);
  CHECK(encode(m).size() == bytesFor(bits));

  // Galileo: 3 bit ephemeris type, 10 bit IOD, 36 bit mask, 8 bit bias masks
  m.system = System::GAL;
  m.satellites = {satellite(5, 3, 3)};
  bits = 16 + (2 + 36) + 7 + (10 + 42) + 20 + (9 + 3 * 18 + 9 + 3 * 11);
  CHECK(encode(m).size() == bytesFor(bits));

  // a satellite number beyond the short mask selects a longer one
  m.satellites = {satellite(40, 1, 1)};
  bits = 16 + (2 + 45) + 7 + (10 + 42) + 20 + (9 + 18 + 9 + 11);
  CHECK(encode(m).size() == bytesFor(bits));
}

TEST_CASE("BeiDou and the long bias masks", "[spartn]") {
  Ocb m;
  m.system = System::BDS;
  OcbSatellite s = satellite(20, 0, 0);
  s.phase = {{0, true, 7, 0.1}, {5, true, 7, -0.2}}; // type 5 needs 15 bits
  s.code = {{1, 0.5}};
  m.satellites = {s};
  Ocb d = spartn_test::decodeOcb(System::BDS, encode(m));
  REQUIRE(d.satellites.size() == 1);
  REQUIRE(d.satellites[0].phase.size() == 2);
  CHECK(d.satellites[0].phase[1].type == 5);
  CHECK(d.satellites[0].phase[1].value == Approx(-0.2).margin(0.00101));
  REQUIRE(d.satellites[0].code.size() == 1);
  CHECK(d.satellites[0].code[0].type == 1);
}

TEST_CASE("Galileo E5 and E6 biases use the types 3 and 4", "[spartn]") {
  Ocb m;
  m.system = System::GAL;
  OcbSatellite s = satellite(7, 0, 0);
  s.phase = {{0, true, 7, 0.1}, {3, true, 7, 0.3}, {4, true, 7, -0.4}};
  s.code = {{3, 0.6}, {4, -0.8}};
  m.satellites = {s};
  Ocb d = spartn_test::decodeOcb(System::GAL, encode(m));
  REQUIRE(d.satellites.size() == 1);
  REQUIRE(d.satellites[0].phase.size() == 3);
  CHECK(d.satellites[0].phase[2].type == 4);
  CHECK(d.satellites[0].phase[2].value == Approx(-0.4).margin(0.00101));
  REQUIRE(d.satellites[0].code.size() == 2);
  CHECK(d.satellites[0].code[1].type == 4);
  CHECK(d.satellites[0].code[1].value == Approx(-0.8).margin(0.0101));
  CHECK(signalTypes(System::GAL) == 5);
}

TEST_CASE("a satellite not to be used carries nothing else", "[spartn]") {
  Ocb m;
  m.satellites = {satellite(1, 1, 1), satellite(2, 1, 1)};
  m.satellites[0].doNotUse = true;
  Ocb d = spartn_test::decodeOcb(System::GPS, encode(m));
  REQUIRE(d.satellites.size() == 2);
  CHECK(d.satellites[0].doNotUse);
  CHECK_FALSE(d.satellites[1].doNotUse);
  CHECK(d.satellites[1].iode == 102);
  size_t bits = 15 + 34 + 1 + 7 + 50 + 20 + (7 + 18 + 7 + 11);
  CHECK(encode(m).size() == bytesFor(bits));
}

TEST_CASE("values are limited to what the fields hold", "[spartn]") {
  CHECK(correctionFits(16.38));
  CHECK_FALSE(correctionFits(16.5));
  CHECK_FALSE(correctionFits(-16.5));
  CHECK(codeBiasFits(20.4));
  CHECK_FALSE(codeBiasFits(20.5));
  Ocb m;
  m.satellites = {satellite(1, 0, 0)};
  m.satellites[0].radial = 100;
  Ocb d = spartn_test::decodeOcb(System::GPS, encode(m));
  CHECK(d.satellites[0].radial == Approx(16.382).margin(0.00101));
}

TEST_CASE("continuity indicators", "[spartn]") {
  CHECK(continuityIndicator(0) == 0);
  CHECK(continuityIndicator(4.9) == 1);
  CHECK(continuityIndicator(5) == 2);
  CHECK(continuityIndicator(119) == 5);
  CHECK(continuityIndicator(1e6) == 7);
  CHECK(continuityTime(7) == 320);
}

TEST_CASE("an area definition is read back", "[spartn]") {
  Gad m;
  m.siou = 5;
  m.aiou = 9;
  Area a;
  a.id = 7;
  a.latitude = 52.3;
  a.longitude = -8.7;
  a.latitudeCount = 5;
  a.longitudeCount = 6;
  a.latitudeSpacing = 0.2;
  a.longitudeSpacing = 3.2;
  m.areas = {a};
  CHECK(encode(m).size() == bytesFor(19 + 47));
  Gad d = spartn_test::decodeGad(encode(m));
  REQUIRE(d.areas.size() == 1);
  CHECK(d.siou == 5);
  CHECK(d.aiou == 9);
  CHECK(d.areas[0].id == 7);
  CHECK(d.areas[0].latitude == Approx(52.3));
  CHECK(d.areas[0].longitude == Approx(-8.7));
  CHECK(d.areas[0].latitudeCount == 5);
  CHECK(d.areas[0].longitudeCount == 6);
  CHECK(d.areas[0].latitudeSpacing == Approx(0.2));
  CHECK(d.areas[0].longitudeSpacing == Approx(3.2));
}

namespace {

HpacArea atmosphere(int nodes, int satellites) {
  HpacArea a;
  a.id = 3;
  a.nodes = nodes;
  Troposphere t;
  t.quality = 3;
  t.averageHydrostatic = 2.31;
  t.constant = 0.15;
  for (int i = 0; i < nodes; ++i)
    t.residual.push_back(0.01 * (i % 5) - 0.02);
  a.troposphere = t;
  std::vector<IonosphereSatellite> sats;
  for (int k = 0; k < satellites; ++k) {
    IonosphereSatellite s;
    s.id = 4 + 3 * k;
    s.quality = 5;
    s.constant = 30 + k;
    for (int i = 0; i < nodes; ++i)
      s.residual.push_back(0.04 * (i % 7) - 0.1);
    sats.push_back(s);
  }
  a.ionosphere = sats;
  return a;
}

} // namespace

TEST_CASE("an atmosphere message is read back", "[spartn]") {
  Hpac m;
  m.system = System::GAL;
  m.siou = 11;
  m.aiou = 2;
  m.areas = {atmosphere(25, 4)};
  Hpac d = spartn_test::decodeHpac(System::GAL, encode(m));
  REQUIRE(d.areas.size() == 1);
  const HpacArea &a = d.areas[0];
  CHECK(d.aiou == 2);
  CHECK(a.id == 3);
  CHECK(a.nodes == 25);
  REQUIRE(a.troposphere);
  CHECK(a.troposphere->quality == 3);
  CHECK(a.troposphere->averageHydrostatic == Approx(2.31).margin(0.0021));
  CHECK(a.troposphere->constant == Approx(0.15).margin(0.0021));
  REQUIRE(a.troposphere->residual.size() == 25);
  CHECK(a.troposphere->residual[3] == Approx(0.01).margin(0.0021));
  REQUIRE(a.ionosphere);
  REQUIRE(a.ionosphere->size() == 4);
  CHECK((*a.ionosphere)[2].id == 10);
  CHECK((*a.ionosphere)[2].constant == Approx(32).margin(0.0201));
  REQUIRE((*a.ionosphere)[2].residual.size() == 25);
  CHECK((*a.ionosphere)[2].residual[9] ==
        Approx(0.04 * 2 - 0.1).margin(0.0201));
}

TEST_CASE("an atmosphere message has the size the format gives", "[spartn]") {
  // header 19; area 19; troposphere 15 + 7 + (1 + 6 * nodes);
  // ionosphere 3 + mask + per satellite (5 + 12 + (2 + 4 * nodes))
  Hpac m;
  m.system = System::GPS;
  m.areas = {atmosphere(25, 4)};
  // troposphere: small constant and residuals (6 bits); ionosphere: small (4
  // bits)
  size_t bits = 19 + 19 + (15 + 7 + (1 + 6 * 25)) + 3 + (2 + 32) +
                4 * (5 + 12 + (2 + 4 * 25));
  CHECK(encode(m).size() == bytesFor(bits));
}

TEST_CASE("the residual size grows with the values", "[spartn]") {
  Hpac m;
  m.areas = {atmosphere(4, 1)};
  (*m.areas[0].ionosphere)[0].residual = {0.0, 1.5, -2.0, 0.1};
  m.areas[0].troposphere->residual = {0.0, 0.3, -0.2, 0.1};
  Hpac d = spartn_test::decodeHpac(System::GPS, encode(m));
  const auto &r = (*d.areas[0].ionosphere)[0].residual;
  CHECK(r[1] == Approx(1.5).margin(0.0201));
  CHECK(r[2] == Approx(-2.0).margin(0.0201));
  const auto &t = d.areas[0].troposphere->residual;
  CHECK(t[1] == Approx(0.3).margin(0.0021));
  CHECK(t[2] == Approx(-0.2).margin(0.0021));
}

TEST_CASE("nodes without a value are marked invalid", "[spartn]") {
  Hpac m;
  m.areas = {atmosphere(4, 2)};
  (*m.areas[0].ionosphere)[0].residual[1] = NAN;
  (*m.areas[0].ionosphere)[1].residual.clear(); // no grid for this satellite
  m.areas[0].troposphere->residual[2] = NAN;
  Hpac d = spartn_test::decodeHpac(System::GPS, encode(m));
  const auto &first = (*d.areas[0].ionosphere)[0].residual;
  CHECK(std::isnan(first[1]));
  CHECK_FALSE(std::isnan(first[0]));
  const auto &second = (*d.areas[0].ionosphere)[1].residual;
  REQUIRE(second.size() == 4);
  for (double v : second)
    CHECK(std::isnan(v));
  CHECK(std::isnan(d.areas[0].troposphere->residual[2]));
}

TEST_CASE("polynomial only atmosphere has no grid", "[spartn]") {
  Hpac m;
  m.areas = {atmosphere(4, 2)};
  m.areas[0].troposphere->residual.clear();
  for (auto &s : *m.areas[0].ionosphere)
    s.residual.clear();
  Hpac d = spartn_test::decodeHpac(System::GPS, encode(m));
  CHECK(d.areas[0].troposphere->residual.empty());
  CHECK((*d.areas[0].ionosphere)[1].residual.empty());
  size_t bits = 19 + 19 + (15 + 7) + 3 + (2 + 32) + 2 * (5 + 12);
  CHECK(encode(m).size() == bytesFor(bits));
}

TEST_CASE("a message travels in a frame", "[spartn]") {
  Ocb m;
  m.satellites = {satellite(9, 2, 2)};
  gnss::GpsTime t = gnss::GpsTime::fromWeekTow(2400, 1000);
  std::vector<uint8_t> frame =
      encodeFrame(kOrbitClockBias, 0, t, 1, 0, encode(m));
  Frame f;
  REQUIRE(decodeFrame(frame.data(), frame.size(), f) == frame.size());
  CHECK(f.type == kOrbitClockBias);
  Ocb d = spartn_test::decodeOcb(System::GPS, f.payload);
  CHECK(d.satellites.at(0).id == 9);
}

TEST_CASE("polynomial type 1 carries slopes in both sizes", "[spartn]") {
  for (bool large : {false, true}) {
    spartn::Hpac m;
    m.system = spartn::System::GPS;
    spartn::HpacArea a;
    a.id = 3;
    spartn::Troposphere t;
    t.quality = 2;
    t.gradient = true;
    t.constant = large ? -0.5 : 0.2;
    t.gradientLat = large ? 0.2 : 0.03;
    t.gradientLon = large ? -0.15 : -0.02;
    a.troposphere = t;
    spartn::IonosphereSatellite s;
    s.id = 7;
    s.quality = 3;
    s.gradient = true;
    s.constant = large ? 150.0 : 12.0;
    s.gradientLat = large ? 40.0 : 5.0;
    s.gradientLon = large ? -30.0 : -2.5;
    a.ionosphere = std::vector<spartn::IonosphereSatellite>{s};
    m.areas = {a};
    spartn::Hpac d = spartn_test::decodeHpac(m.system, spartn::encode(m));
    const spartn::Troposphere &dt = *d.areas[0].troposphere;
    CHECK(dt.gradient);
    CHECK(dt.constant == Approx(t.constant).margin(0.0021));
    CHECK(dt.gradientLat == Approx(t.gradientLat).margin(0.00051));
    CHECK(dt.gradientLon == Approx(t.gradientLon).margin(0.00051));
    const spartn::IonosphereSatellite &ds = (*d.areas[0].ionosphere)[0];
    CHECK(ds.gradient);
    CHECK(ds.constant == Approx(s.constant).margin(0.021));
    CHECK(ds.gradientLat == Approx(s.gradientLat).margin(0.0041));
    CHECK(ds.gradientLon == Approx(s.gradientLon).margin(0.0041));
  }
}

TEST_CASE("the troposphere constant is offset by 0.252 m", "[spartn]") {
  // from a real service: raw 195 in the large field is +0.012 m
  spartn::Hpac m;
  spartn::HpacArea a;
  spartn::Troposphere t;
  t.constant = 0.012;
  a.troposphere = t;
  m.areas = {a};
  std::vector<uint8_t> bytes = spartn::encode(m);
  // header 19 bits, area 8+7+2+2, type 3, quality 3, average 8, size 1
  ssrz::BitReader r(bytes.data(), bytes.size());
  r.u(19 + 19 + 3 + 3 + 8);
  CHECK(r.u(1) == 0); // small: 0 .. 0.504 m
  CHECK(r.u(7) == 3); // 0.012 / 0.004
}

TEST_CASE("frames are described for the debug log", "[spartn]") {
  Ocb ocb;
  ocb.system = System::GAL;
  ocb.endOfSet = true;
  ocb.siou = 7;
  gnss::GpsTime t = gnss::GpsTime::fromWeekTow(2448, 490235);
  std::vector<uint8_t> bytes =
      encodeFrame(kOrbitClockBias, 2, t, 6, 12, encode(ocb));
  Gad gad;
  gad.aiou = 3;
  gad.areas.resize(1);
  gad.areas[0].id = 9;
  gad.areas[0].latitude = 52.5;
  gad.areas[0].longitude = 6.4;
  gad.areas[0].latitudeCount = gad.areas[0].longitudeCount = 8;
  gad.areas[0].latitudeSpacing = 3.2;
  gad.areas[0].longitudeSpacing = 0.5;
  std::vector<uint8_t> second =
      encodeFrame(kAreaDefinition, 0, t, 6, 12, encode(gad), 2, false);
  bytes.insert(bytes.end(), second.begin(), second.end());

  std::vector<std::string> lines = describe(bytes);
  REQUIRE(lines.size() == 2);
  auto has = [](const std::string &line, const char *text) {
    return line.find(text) != std::string::npos;
  };
  CHECK(has(lines[0], "0-2 OCB Galileo"));
  CHECK(has(lines[0], "SIOU 7"));
  CHECK(has(lines[0], "end of set 1"));
  CHECK(has(lines[0], "time tag type 1 (32 bit)"));
  CHECK(has(lines[0], "week 2448 second 490235"));
  CHECK(has(lines[0], "solution 6, processor 12"));
  CHECK(has(lines[0], "CRC-24"));
  CHECK(has(lines[1], "2-0 GAD"));
  CHECK(has(lines[1], "AIOU 3"));
  CHECK(has(lines[1], "area 9 NW 52.5/6.4, 8x8 nodes, 3.2/0.5 deg"));
  CHECK(has(lines[1], "time tag type 0 (16 bit)"));
  // damage is reported, not skipped
  bytes[bytes.size() / 2] ^= 0x10;
  lines = describe(bytes);
  CHECK(has(lines.back(), "not a frame"));
}

TEST_CASE("biases follow the order of the mask", "[spartn]") {
  Ocb m;
  m.system = System::BDS;
  OcbSatellite s = satellite(20, 0, 0);
  // SSRZ lists B1I, B3I, B2b, B1C, B2a: the SPARTN types are 0, 3, 2, 4, 1
  s.phase = {{0, true, 7, 0.1},
             {3, true, 6, 0.2},
             {2, true, 5, 0.3},
             {4, true, 4, 0.4},
             {1, true, 3, 0.5}};
  s.code = {{0, 0.1}, {3, 0.2}, {2, 0.3}};
  m.satellites = {s};
  Ocb d = spartn_test::decodeOcb(System::BDS, encode(m));
  REQUIRE(d.satellites.size() == 1);
  REQUIRE(d.satellites[0].phase.size() == 5);
  for (int i = 0; i < 5; ++i) {
    CHECK(d.satellites[0].phase[i].type == i);
    CHECK(d.satellites[0].phase[i].value == Approx(0.1 * (i == 0   ? 1
                                                          : i == 1 ? 5
                                                          : i == 2 ? 3
                                                          : i == 3 ? 2
                                                                   : 4))
                                                .margin(0.00101));
  }
  REQUIRE(d.satellites[0].code.size() == 3);
  CHECK(d.satellites[0].code[1].type == 2);
  CHECK(d.satellites[0].code[1].value == Approx(0.3).margin(0.0101));
  CHECK(d.satellites[0].code[2].type == 3);
}

TEST_CASE("a frame is dumped as hex", "[spartn]") {
  Gad gad;
  gad.areas.resize(1);
  gnss::GpsTime t = gnss::GpsTime::fromWeekTow(2448, 490235);
  std::vector<uint8_t> bytes =
      encodeFrame(kAreaDefinition, 0, t, 6, 12, encode(gad));
  std::vector<uint8_t> second =
      encodeFrame(kAreaDefinition, 0, t, 6, 12, encode(gad));
  bytes.insert(bytes.end(), second.begin(), second.end());
  std::vector<std::string> lines = hexdump(bytes);
  REQUIRE(lines.size() == 2);
  std::string expected = "2-0 GAD";
  CHECK(lines[0].compare(0, expected.size(), expected) == 0);
  // the preamble is the first byte of the frame
  CHECK(lines[0].find(": 73 ") != std::string::npos);
  // two characters and a space per byte
  CHECK(std::count(lines[0].begin(), lines[0].end(), ' ') >=
        static_cast<long>(bytes.size() / 2));
  bytes.push_back(0x55);
  lines = hexdump(bytes);
  REQUIRE(lines.size() == 3);
  CHECK(lines[2] == "not a frame: 55");
}
