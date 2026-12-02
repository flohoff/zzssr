/// Datum transformation, NMEA input, satellite antennas, observation assembly,
/// RTCM output and the converter as a whole.

#include "convert/converter.hpp"
#include "convert/datum.hpp"
#include "io/nmea.hpp"
#include "osr/antenna.hpp"
#include "osr/site.hpp"
#include "rtcm/encoder.hpp"
#include "ssrz/signals.hpp"
#include "support_eph.hpp"

#include <malloc.h>
#include <sstream>

using namespace testing;
using Catch::Approx;
using gnss::radians;
using gnss::Vec3;

namespace {

const char *kDatum =
    "# comment\n"
    "\n"
    "FROM=ETRF_R2025 TO=ITRF20 T0=2015.0  DX=-4.11393 DY=-5.19830 "
    "DZ=10.11455 RX=-0.8878 RY=-12.7748 RZ=22.2616  S=-0.7892  "
    "DXDOT=-0.00000 DYDOT=-0.00000 DZDOT=-0.00000 RXDOT=-0.0860 "
    "RYDOT=-0.5190 RZDOT=0.7530  SDOT=-0.00000\r\n";

/// 50 N, 10 E, 200 m
const Vec3 kStation{4045583.0098, 713345.4373, 4862942.2466};

std::vector<convert::DatumTransform> datums(const std::string &text) {
  std::istringstream in(text);
  return convert::parseDatumFile(in);
}

/// NMEA sentence with checksum.
std::string nmea(const std::string &body) {
  unsigned sum = 0;
  for (char c : body)
    sum ^= static_cast<unsigned char>(c);
  char tail[8];
  std::snprintf(tail, sizeof tail, "*%02X", sum);
  return "$" + body + tail;
}

/// A line of an ANTEX file: content in columns 1-60, then the label.
std::string antexLine(std::string content, const std::string &label) {
  content.resize(60, ' ');
  return content + label + "\n";
}

std::string antexFrequency(const std::string &name, const std::string &offset,
                           const std::string &variation) {
  return antexLine("   " + name, "START OF FREQUENCY") +
         antexLine(offset, "NORTH / EAST / UP") + "   NOAZI " + variation +
         "\n" + antexLine("   " + name, "END OF FREQUENCY");
}

std::string antexSatellite(const std::string &prn, const std::string &from,
                           const std::string &until, double z5) {
  char offset[64];
  std::snprintf(offset, sizeof offset, "   10.00     20.00   %7.2f", z5);
  std::string s = antexLine("", "START OF ANTENNA") +
                  antexLine("TEST BLOCK          " + prn +
                                "                 G001      2000-001A ",
                            "TYPE / SERIAL NO") +
                  antexLine("     0.0  10.0   5.0", "ZEN1 / ZEN2 / DZEN") +
                  antexLine(from, "VALID FROM");
  if (!until.empty())
    s += antexLine(until, "VALID UNTIL");
  return s +
         antexFrequency("G01", "    0.00      0.00   1000.00",
                        "    1.00    2.00    3.00") +
         antexFrequency("G05", offset, "    4.00    6.00   10.00") +
         antexLine("", "END OF ANTENNA");
}

std::string antexFile() {
  return antexLine("     1.4            M", "ANTEX VERSION / SYST") +
         // a receiver antenna, to be skipped
         antexLine("", "START OF ANTENNA") +
         antexLine("GPPNULLANTENNA  NONE", "TYPE / SERIAL NO") +
         antexFrequency("G01", "    0.00      0.00      0.00", "    0.00") +
         antexLine("", "END OF ANTENNA") +
         antexSatellite("G05", "  2000     1     1     0     0    0.0000000",
                        "  2009    12    31    23    59   59.9999999", 100) +
         antexSatellite("G05", "  2010     1     1     0     0    0.0000000",
                        "", 700);
}

} // namespace

// --- datum ------------------------------------------------------------------

TEST_CASE("decimal year", "[datum]") {
  CHECK(convert::decimalYear(gnss::GpsTime{0, 0}) == Approx(1980 + 5.0 / 366));
  CHECK(convert::decimalYear(at(59630)) == Approx(2026.911).margin(1e-3));
  // 1 January 2000
  CHECK(convert::decimalYear({7300 * 86400, 0}) == Approx(2000.0));
  CHECK(convert::decimalYear({(7300 + 366) * 86400, 0}) == Approx(2001.0));
}

TEST_CASE("datum file parsing", "[datum]") {
  auto all = datums(kDatum);
  REQUIRE(all.size() == 1);
  CHECK(all[0].from == "ETRF_R2025");
  CHECK(all[0].to == "ITRF20");
  CHECK(all[0].epoch == 2015);
  CHECK(all[0].shift[2] == Approx(10.11455));
  CHECK(all[0].rotation[1] == Approx(-12.7748));
  CHECK(all[0].scale == Approx(-0.7892));
  CHECK(all[0].rotationRate[2] == Approx(0.7530));
  CHECK(datums("# nothing\n").empty());
}

TEST_CASE("malformed datum definitions", "[datum]") {
  CHECK_THROWS(datums("FROM=a TO=b\n"));
  CHECK_THROWS(datums("hello\n"));
  std::string bad = kDatum;
  bad.replace(bad.find("-4.11393"), 8, "xx");
  CHECK_THROWS(datums(bad));
}

TEST_CASE("transformation to the satellite frame", "[datum]") {
  auto t = convert::findDatum(datums(kDatum), "ETRF_R2025", "ITRF20");
  REQUIRE(t);
  using gnss::operator-;
  using gnss::operator+;
  Vec3 moved =
      t->apply(kStation, at(59630)) + osr::solidEarthTide(kStation, at(59630));
  Vec3 d = moved - kStation;
  // verified: observations at this position match those of the reference
  // converter
  CHECK(d[0] == Approx(-0.657).margin(0.004));
  CHECK(d[1] == Approx(0.598).margin(0.004));
  CHECK(d[2] == Approx(0.378).margin(0.004));
}

TEST_CASE("inverse and lookup", "[datum]") {
  auto all = datums(kDatum);
  auto forward = convert::findDatum(all, "ETRF_R2025", "ITRF20");
  auto back = convert::findDatum(all, "ITRF20", "ETRF_R2025");
  REQUIRE(back);
  CHECK(back->from == "ITRF20");
  Vec3 there = forward->apply(kStation, at(0));
  Vec3 again = back->apply(there, at(0));
  using gnss::operator-;
  CHECK(gnss::norm(again - kStation) < 1e-4);
  auto same = convert::findDatum(all, "ITRF20", "ITRF20");
  CHECK(gnss::norm(same->apply(kStation, at(0)) - kStation) == 0);
  CHECK_FALSE(convert::findDatum(all, "ITRF20", "ETRF2000"));
}

// --- NMEA -------------------------------------------------------------------

TEST_CASE("GGA parsing", "[nmea]") {
  auto fix = io::parseGga(
      nmea("GNGGA,163157.00,5000.12345678,N,01000.12345678,E,1,07,2.2,"
           "152.0000,M,48.0000,M,,"));
  REQUIRE(fix);
  CHECK(fix->timeOfDay == Approx(16 * 3600 + 31 * 60 + 57));
  CHECK(fix->position.lat == Approx(radians(50 + 0.12345678 / 60)));
  CHECK(fix->position.lon == Approx(radians(10 + 0.12345678 / 60)));
  CHECK(fix->position.height == Approx(152 + 48));
  CHECK(fix->quality == 1);
}

TEST_CASE("GGA in the south west", "[nmea]") {
  auto fix = io::parseGga(
      nmea("GPGGA,000000.50,3330.000,S,07045.000,W,4,10,1,10,M,,M,,"));
  REQUIRE(fix);
  CHECK(fix->position.lat == Approx(radians(-33.5)));
  CHECK(fix->position.lon == Approx(radians(-70.75)));
  CHECK(fix->position.height == 10);
  CHECK(fix->timeOfDay == 0.5);
}

TEST_CASE("GGA rejects bad input", "[nmea]") {
  std::string good = "GPGGA,120000,5200,N,00800,E,1,07,1,10,M,45,M,,";
  CHECK(io::parseGga(nmea(good)));
  std::string wrong = nmea(good);
  wrong.back() = wrong.back() == '0' ? '1' : '0';
  CHECK_FALSE(io::parseGga(wrong));
  CHECK_FALSE(io::parseGga(""));
  CHECK_FALSE(io::parseGga("$GPGGA*"));
  CHECK_FALSE(io::parseGga(nmea("GPZDA,120000,01,01,2026,00,00")));
  for (const char *body : {"GPGGA,,5200,N,00800,E,1,07,1,10,M,45,M,,",
                           "GPGGA,250000,5200,N,00800,E,1,07,1,10,M,45,M,,",
                           "GPGGA,120000,,N,00800,E,1,07,1,10,M,45,M,,",
                           "GPGGA,120000,5200,X,00800,E,1,07,1,10,M,45,M,,",
                           "GPGGA,120000,9900,N,00800,E,1,07,1,10,M,45,M,,",
                           "GPGGA,120000,5200,N,00800,E,,07,1,10,M,45,M,,",
                           "GPGGA,120000,5200,N,00800,E,1,07,1,abc,M,45,M,,",
                           "GPGGA,120000,5200,N"})
    CHECK_FALSE(io::parseGga(nmea(body)));
}

TEST_CASE("lines are cut out of mixed data", "[nmea]") {
  io::LineSplitter s;
  std::string data = std::string("\xb5\x62\x01$GP") + "A,1*00\r\n" +
                     "noise\n$GPB\x01garbage\n$GP$GPC,2*00\n";
  std::vector<std::string> all;
  for (char c : data) // byte by byte
    for (auto &l : s.feed(&c, 1))
      all.push_back(l);
  CHECK(all == std::vector<std::string>{"$GPA,1*00", "$GPC,2*00"});
  std::string longLine = "$" + std::string(500, 'x') + "\n";
  CHECK(s.feed(longLine.data(), longLine.size()).empty());
}

TEST_CASE("UTC time of day becomes GPS time", "[nmea]") {
  gnss::GpsTime ref = at(59535); // 16:32:15 GPS, 16:31:57 UTC
  CHECK(io::fromUtcTimeOfDay(16 * 3600 + 31 * 60 + 57, ref, 18) == ref);
  // across midnight in both directions
  gnss::GpsTime night = at(86400 + 18 + 5); // 00:00:05 UTC
  CHECK(io::fromUtcTimeOfDay(86399, night, 18).since(night) == Approx(-6));
  gnss::GpsTime evening = at(86400 + 18 - 5);
  CHECK(io::fromUtcTimeOfDay(1, evening, 18).since(evening) == Approx(6));
}

// --- satellite antennas -----------------------------------------------------

TEST_CASE("ANTEX satellite entries", "[antenna]") {
  osr::SatelliteAntennas a;
  std::istringstream in(antexFile());
  a.read(in);
  CHECK(a.size() == 2); // the receiver antenna is not counted
  const auto *old =
      a.find({ssrz::GPS, 5}, gnss::GpsTime::fromWeekTow(1100, 0)); // 2001
  REQUIRE(old);
  CHECK(old->frequencies.at(5).offset[2] == Approx(0.1));
  const auto *now = a.find({ssrz::GPS, 5}, at(0));
  REQUIRE(now);
  CHECK(now->frequencies.at(5).offset[0] == Approx(0.01));
  CHECK(now->frequencies.at(5).offset[2] == Approx(0.7));
  CHECK(now->angleStep == 5);
  CHECK(now->frequencies.at(5).variation.size() == 3);
  CHECK_FALSE(a.find({ssrz::GPS, 6}, at(0)));
  // before the first entry
  CHECK_FALSE(a.find({ssrz::GPS, 5}, gnss::GpsTime{0, 0}));
}

TEST_CASE("ANTEX validity dates are exact", "[antenna]") {
  osr::SatelliteAntennas a;
  std::istringstream in(antexFile());
  a.read(in);
  // 1 January 2010 is GPS week 1564, day 5
  gnss::GpsTime change = gnss::GpsTime::fromWeekTow(1564, 5 * 86400.0);
  ssrz::SatId g5{ssrz::GPS, 5};
  CHECK(a.find(g5, change.plus(-1))->frequencies.at(5).offset[2] ==
        Approx(0.1));
  CHECK(a.find(g5, change)->frequencies.at(5).offset[2] == Approx(0.7));
}

TEST_CASE("ANTEX without satellites is refused", "[antenna]") {
  osr::SatelliteAntennas a;
  std::istringstream empty("");
  CHECK_THROWS(a.read(empty));
}

TEST_CASE("antenna phase correction", "[antenna]") {
  osr::SatelliteAntennas a;
  std::istringstream in(antexFile());
  a.read(in);
  const Vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  ssrz::SatId g5{ssrz::GPS, 5};
  // looking straight down: offset difference -(0.7 - 1.0), variation at 0
  CHECK(a.phaseCorrection(g5, 5, {0, 0, 1}, axes, at(0)) ==
        Approx(0.3 + 0.004));
  // the reference frequency only has its variation
  CHECK(a.phaseCorrection(g5, 1, {0, 0, 1}, axes, at(0)) == Approx(0.001));
  // 7.5 degrees from the nadir, partly along x
  double s = std::sin(radians(7.5)), c = std::cos(radians(7.5));
  CHECK(a.phaseCorrection(g5, 5, {s, 0, c}, axes, at(0)) ==
        Approx(-(0.01 * s - 0.3 * c) + 0.008));
  // beyond the table the last value holds
  Vec3 wide{std::sin(radians(40.0)), 0, std::cos(radians(40.0))};
  CHECK(a.phaseCorrection(g5, 1, wide, axes, at(0)) == Approx(0.003));
  CHECK(a.phaseCorrection(g5, 7, {0, 0, 1}, axes, at(0)) == 0);
  CHECK(a.phaseCorrection({ssrz::GAL, 5}, 5, {0, 0, 1}, axes, at(0)) == 0);
}

TEST_CASE("satellite body axes", "[antenna]") {
  Vec3 axes[3];
  Vec3 position{26e6, 0, 0}, velocity{100, 0, 3000};
  osr::satelliteAxes(position, velocity, axes);
  CHECK(axes[2][0] == Approx(-1)); // to the Earth
  for (int i = 0; i < 3; ++i) {
    CHECK(gnss::norm(axes[i]) == Approx(1));
    CHECK(gnss::dot(axes[i], axes[(i + 1) % 3]) == Approx(0).margin(1e-12));
  }
  // y follows the velocity including the Earth rotation
  CHECK(axes[1][1] > 0.5);
  CHECK(axes[1][2] > 0.5);
}

// --- RTCM output ------------------------------------------------------------

namespace {
std::vector<int> frameTypes(const Bytes &data) {
  ssrz::FrameParser p;
  p.feed(data.data(), data.size());
  std::vector<int> types;
  Bytes payload;
  while (p.next(payload, true))
    types.push_back(payload[0] << 4 | payload[1] >> 4);
  CHECK(p.skipped() == 0);
  return types;
}

convert::SatelliteObservation observation(int sys, int id) {
  int l1 = ssrz::signalBit(sys, "1C");
  return {{sys, id}, 1.0, {{l1, 2.2e7, 1.156e8, true}}};
}
} // namespace

TEST_CASE("RTCM frames of an epoch", "[rtcm]") {
  rtcm::Encoder e;
  auto all = e.encode(at(100), kStation,
                      {observation(ssrz::GPS, 5), observation(ssrz::GAL, 31)});
  CHECK(frameTypes(all) == std::vector<int>{1006, 1008, 1033, 1074, 1094});
  auto gps = e.encode(at(101), kStation, {observation(ssrz::GPS, 5)});
  CHECK(frameTypes(gps) == std::vector<int>{1006, 1008, 1033, 1074});
  auto galileo = e.encode(at(102), kStation, {observation(ssrz::GAL, 31)});
  CHECK(frameTypes(galileo) == std::vector<int>{1006, 1008, 1033, 1094});
  CHECK(frameTypes(e.encode(at(103), kStation, {})) ==
        std::vector<int>{1006, 1008, 1033});
}

TEST_CASE("unsupported satellites are not encoded", "[rtcm]") {
  rtcm::Encoder e;
  auto out = e.encode(at(100), kStation,
                      {{{ssrz::QZS, 3}, 1.0, {{0, 2e7, std::nullopt}}},
                       {{ssrz::GPS, 200}, 1.0, {{0, 2e7, std::nullopt}}}});
  CHECK(frameTypes(out) == std::vector<int>{1006, 1008, 1033});
}

TEST_CASE("RTCM frames of all four systems", "[rtcm]") {
  rtcm::Encoder e;
  auto out = e.encode(at(100), kStation,
                      {observation(ssrz::GPS, 5),
                       observation(ssrz::GAL, 31),
                       {{ssrz::GLO, 3},
                        1.0,
                        {{ssrz::signalBit(ssrz::GLO, "1C"), 2.1e7, 1.1e8}},
                        5},
                       {{ssrz::BDS, 23},
                        1.0,
                        {{ssrz::signalBit(ssrz::BDS, "2I"), 2.2e7, 1.1e8},
                         {ssrz::signalBit(ssrz::BDS, "6I"), 2.2e7, 9.3e7}}}});
  CHECK(frameTypes(out) ==
        std::vector<int>{1006, 1008, 1033, 1230, 1074, 1084, 1094, 1124});
}

TEST_CASE("the GLONASS biases are zero, not leftover memory", "[rtcm]") {
  // glibc fills all memory it hands out with a pattern
  struct Perturb {
    Perturb() { mallopt(M_PERTURB, 0xA5); }
    ~Perturb() { mallopt(M_PERTURB, 0); }
  } perturb;
  rtcm::Encoder e;
  Bytes out = e.encode(at(100), kStation, {observation(ssrz::GLO, 3)});
  ssrz::FrameParser p;
  p.feed(out.data(), out.size());
  Bytes payload;
  bool found = false;
  while (p.next(payload, true)) {
    if ((payload[0] << 4 | payload[1] >> 4) != 1230)
      continue;
    found = true;
    REQUIRE(payload.size() == 12);
    // type and station (24 bits), alignment flag and signal mask, four biases
    CHECK(payload[3] == 0x0F);
    CHECK(Bytes(payload.begin() + 4, payload.end()) == Bytes(8, 0));
  }
  CHECK(found);
}

TEST_CASE("a large system is spread over several messages", "[rtcm]") {
  rtcm::Encoder e;
  std::vector<convert::SatelliteObservation> many;
  for (int id = 1; id <= 40; ++id)
    many.push_back({{ssrz::BDS, id},
                    1.0,
                    {{ssrz::signalBit(ssrz::BDS, "2I"), 2.2e7, 1.1e8},
                     {ssrz::signalBit(ssrz::BDS, "6I"), 2.2e7, 9.3e7}}});
  // 32 satellites with two signals fill one message
  CHECK(frameTypes(e.encode(at(100), kStation, many)) ==
        std::vector<int>{1006, 1008, 1033, 1124, 1124});
}

// --- converter --------------------------------------------------------------

TEST_CASE("the converter needs the time and a fix", "[converter]") {
  convert::DatumTransform identity;
  convert::Converter c(identity);
  io::GgaFix fix;
  fix.timeOfDay = 59520;
  fix.position = {radians(52), radians(8), 100};
  CHECK_FALSE(c.rover(fix)); // no fix
  CHECK_FALSE(c.station());
  fix.quality = 1;
  CHECK_FALSE(c.rover(fix)); // time unknown
  REQUIRE(c.station());      // but the station is placed
  auto p = gnss::toGeodetic(*c.station());
  CHECK(p.lat == Approx(radians(52) + 100 / 6370e3));
  CHECK(p.lon == Approx(radians(8)));
  CHECK(p.height == Approx(100).margin(1e-6));

  BitWriter tag = message(9);
  tag.pc(6, 2, 1).u(2447, 12).u(59535, 20);
  c.input(tag.bytes());
  auto epoch = c.rover(fix);
  REQUIRE(epoch);
  // UTC 16:32:00 plus 18 leap seconds plus the one second offset
  CHECK(epoch->time.tow() == Approx(59520 + 18 + 1));
  CHECK(epoch->observations.empty());
  CHECK_FALSE(epoch->rtcm.empty());
  CHECK_FALSE(c.rover(fix)); // the same time again
  fix.timeOfDay -= 10;
  CHECK_FALSE(c.rover(fix)); // going backwards
  // one report far ahead must not silence everything after it
  io::GgaFix wrong = fix;
  wrong.timeOfDay += 3600;
  CHECK(c.rover(wrong));
  CHECK(c.rover(fix));

  // the station stays where it was placed
  Vec3 before = *c.station();
  fix.timeOfDay += 100;
  fix.position.lat = radians(53);
  CHECK(c.rover(fix));
  CHECK(*c.station() == before);
}

TEST_CASE("converter output from a complete interval", "[converter]") {
  // One GPS satellite straight above, with every correction a service sends,
  // all zero except the clock.
  convert::DatumTransform identity;
  convert::ConverterOptions options;
  options.stationOffset = 0;
  convert::Converter c(identity, options);

  Kepler k;
  k.omega0 = std::remainder(kEarthRate * 7200 / M_PI, 2.0);
  c.input(rtcm1019(k)); // before the time is known: held back
  c.input(zm011({{{ssrz::GPS, {5}}}}, {{{ssrz::GPS, {5}}}}));
  c.input(zm012(0, {lowRateMeta({}), vtecMeta()}));
  BitWriter tag = message(9);
  tag.pc(6, 2, 1).u(2447, 12).u(7190, 20);
  c.input(tag.bytes());
  BitWriter low = message(2);
  low.u(0, 2).flag(false).u(0, 10).flag(true).flags({1});
  low.u(k.iod, 8).block({0}).block({0}).block({0}).block({0});
  low.block({0, 0});
  for (int i = 0; i < 3; ++i)
    low.flag(true).u(0, 16).pc(0, 1);
  c.input(low.bytes());

  io::GgaFix fix;
  fix.quality = 4;
  fix.position = {0, 0, 0};
  fix.timeOfDay = 7200 - 18;
  // the global ionosphere of this interval is still missing
  auto early = c.rover(fix);
  REQUIRE(early);
  CHECK(early->observations.empty());

  BitWriter vtec = message(6);
  vtec.u(0, 10).flag(true).pc(0, 3, 1).rice(100000, 10, true);
  c.input(vtec.bytes());
  fix.timeOfDay += 1;
  auto epoch = c.rover(fix);
  REQUIRE(epoch);
  REQUIRE(epoch->observations.size() == 1);
  const auto &sat = epoch->observations[0];
  CHECK(sat.sat == ssrz::SatId{ssrz::GPS, 5});
  CHECK(sat.elevation > 1.5);
  REQUIRE(sat.signals.size() == 3);
  const auto &l1 = sat.signals[0];
  REQUIRE(l1.phase);
  CHECK(l1.slip);
  double wavelength = gnss::kSpeedOfLight / 1575.42e6;
  // about 20000 km plus 10 TECU ionosphere and 2.5 m troposphere
  CHECK(l1.code == Approx(2.0183e7).epsilon(1e-3));
  // the phase starts close to the code
  CHECK(std::fabs(*l1.phase * wavelength - l1.code) <= wavelength / 2);
  // between frequencies the ionosphere differs on code and, with the opposite
  // sign, on phase
  const auto &l2 = sat.signals[1];
  double iono1 = 10 * 40.3e16 / (1575.42e6 * 1575.42e6);
  double iono2 = 10 * 40.3e16 / (1227.60e6 * 1227.60e6);
  CHECK(l2.code - l1.code == Approx(iono2 - iono1).margin(1e-6));

  fix.timeOfDay += 1;
  auto next = c.rover(fix);
  REQUIRE(next);
  const auto &again = next->observations.at(0).signals[0];
  CHECK_FALSE(again.slip);
  // the ambiguity is kept: code and phase change alike
  CHECK((*again.phase - *l1.phase) * wavelength ==
        Approx(again.code - l1.code).margin(1e-3));
  // after a pause the phase starts over
  fix.timeOfDay += 60;
  auto later = c.rover(fix);
  REQUIRE(later);
  CHECK(later->observations.at(0).signals[0].slip);
  // and finally the corrections are too old
  fix.timeOfDay += 200;
  CHECK(c.rover(fix)->observations.empty());
}
