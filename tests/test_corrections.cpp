/// Correction messages ZM001..ZM007.

#include "support.hpp"

#include <algorithm>

using namespace ssrz;
using namespace testing;
using Catch::Approx;

namespace {
const std::vector<SatId> kSats{
    {GPS, 1}, {GPS, 5}, {GLO, 2}, {GAL, 3}, {GAL, 11}};

/// Decoder that also has low rate corrections for the listed satellites.
Decoder withLowRate(const std::vector<int> &present = {1, 1, 1, 1, 1}) {
  Decoder d = readyDecoder();
  LowRateMessage m;
  m.present = present;
  decodeOk<LowRate>(d, m.bytes());
  return d;
}

/// ZM003 header up to the satellite data.
BitWriter gridIonoHeader(int grid = 1, int iod = 0) {
  BitWriter w = message(3);
  w.u(23, 10).pc(grid - 1, 4).u(iod, 3).flag(true);
  return w;
}

/// ZM013 with one chain of `n` points along a line; the predictor of every
/// point from the fourth on uses (i-1, i-2, i-3).
Bytes predictorGrid(int n) {
  BitWriter w = message(13);
  w.pc(3, 8).pc(1, 4).pc(0, 4).u(0, 3).pc(4, 2).u(1, 8).pc(0, 4);
  w.pc(n - 1, 5).pc(20, 4).rice(900000, 20).rice(150000, 20);
  w.pc(10, 4).rice(1000, 10).rice(0, 10);
  for (int i = 2; i < n; ++i)
    w.rice(0, 10).rice(0, 10);
  std::vector<int> yes(n - 2, 1), no(n - 2, 0);
  w.flags(yes).flags(yes).flags(no).flags(no);
  w.flag(false).flag(true);
  for (int i = 3; i < n; ++i)
    w.pc(0, 2).pc(1, 2).pc(2, 2);
  return w.bytes();
}
} // namespace

// --- ZM002 ------------------------------------------------------------------

TEST_CASE("low rate needs groups and metadata", "[corrections][lowrate]") {
  Decoder d;
  LowRateMessage m;
  CHECK(d.decode(m.bytes()).status == Result::PENDING);
  decodeOk<GroupsUpdate>(d, zm011(standardGroups(), standardGroups()));
  CHECK(d.decode(m.bytes()).status == Result::PENDING);
  decodeOk<MetadataUpdate>(d, zm012(0, {highRateMeta()}));
  CHECK(d.decode(m.bytes()).status == Result::PENDING); // no low rate block
}

TEST_CASE("low rate with another IOD is pending", "[corrections][lowrate]") {
  Decoder d = readyDecoder();
  LowRateMessage m;
  m.iod = 1;
  Result r = d.decode(m.bytes());
  CHECK(r.status == Result::PENDING);
  CHECK(std::holds_alternative<std::monostate>(r.message));
}

TEST_CASE("low rate satellite values", "[corrections][lowrate]") {
  Decoder d = readyDecoder();
  LowRateMessage in;
  in.time = 120;
  auto m = decodeOk<LowRate>(d, in.bytes());
  CHECK(m.iod == 0);
  CHECK(m.time == 120);
  CHECK_FALSE(m.announce);
  REQUIRE(m.sats.size() == 5);
  for (int k = 0; k < 5; ++k) {
    const SatLowRate &s = m.sats[k];
    INFO("satellite " << k);
    CHECK(s.sat == kSats[k]);
    CHECK(s.iod == 10 + k);
    REQUIRE(s.clock.size() == 1);
    CHECK(s.clock[0] == Approx((100 + k) * 0.01));
    REQUIRE(s.orbit.size() == 3);
    CHECK(s.orbit[0] == Approx(k * 1e-4));
    CHECK(s.orbit[1] == Approx(-k * 4e-4));
    CHECK(s.orbit[2] == Approx(2 * k * 8e-4));
    CHECK(s.velocity.empty());
  }
}

TEST_CASE("code biases are ordered by signal, then satellite",
          "[corrections][lowrate]") {
  Decoder d = readyDecoder();
  auto m = decodeOk<LowRate>(d, LowRateMessage{}.bytes());
  const std::vector<std::vector<int>> signals{{G1C, G2W, G5Q},
                                              {G1C, G2W, G5Q},
                                              {R1C, R2P, R2C},
                                              {E1C, E5Q, E7Q},
                                              {E1C, E5Q, E7Q}};
  for (int k = 0; k < 5; ++k) {
    const auto &code = m.sats[k].code;
    REQUIRE(code.size() == 3);
    for (int i = 0; i < 3; ++i) {
      INFO("satellite " << k << " signal " << i);
      CHECK(code[i].signal == signals[k][i]);
      // the first signal is the reference and not transmitted
      double expected = i ? (1000 * k + signals[k][i]) * 1e-4 : 0.0;
      CHECK(code[i].value == Approx(expected));
    }
  }
}

TEST_CASE("phase biases", "[corrections][lowrate]") {
  Decoder d = readyDecoder();
  auto m = decodeOk<LowRate>(d, LowRateMessage{}.bytes());
  for (int k = 0; k < 5; ++k) {
    const auto &phase = m.sats[k].phase;
    REQUIRE(phase.size() == 3);
    for (const PhaseBias &b : phase) {
      CHECK(b.value == Approx((100 * k + b.signal) * 10.0 / 65536));
      CHECK(b.discontinuity == k % 3);
    }
  }
}

TEST_CASE("invalid phase biases are omitted", "[corrections][lowrate]") {
  Decoder d = readyDecoder();
  BitWriter w = message(2);
  w.u(0, 2).flag(true).u(899, 10).flag(true).flags({1, 0, 0, 0, 0});
  w.u(255, 8).block({1}).block({0}).block({0}).block({0});
  w.block({5, BitWriter::kInvalid});
  w.flag(false); // 1C invalid
  w.flag(true).u(65535, 16).pc(4, 1);
  w.flag(false); // 5Q invalid
  auto m = decodeOk<LowRate>(d, w.bytes());
  CHECK(m.announce);
  CHECK(m.time == 899);
  const SatLowRate &s = m.sats.at(0);
  CHECK(s.iod == 255);
  REQUIRE(s.phase.size() == 1);
  CHECK(s.phase[0].signal == G2W);
  CHECK(s.phase[0].value == Approx(65535 * 10.0 / 65536));
  CHECK(s.phase[0].discontinuity == 4);
  CHECK(s.code[1].value == Approx(5e-4));
  CHECK(std::isnan(s.code[2].value));
}

TEST_CASE("only present satellites are transmitted", "[corrections][lowrate]") {
  Decoder d = readyDecoder();
  LowRateMessage in;
  in.present = {0, 1, 0, 0, 1};
  auto m = decodeOk<LowRate>(d, in.bytes());
  REQUIRE(m.sats.size() == 2);
  CHECK(m.sats[0].sat == SatId{GPS, 5});
  CHECK(m.sats[1].sat == SatId{GAL, 11});
  CHECK(m.sats[1].iod == 11);
}

TEST_CASE("low rate without satellites", "[corrections][lowrate]") {
  Decoder d = readyDecoder();
  LowRateMessage in;
  in.present = {0, 0, 0, 0, 0};
  CHECK(decodeOk<LowRate>(d, in.bytes()).sats.empty());
}

TEST_CASE("two clock terms, velocity and Rice blocks per system",
          "[corrections][lowrate]") {
  LowRateOptions o;
  o.secondClock = o.velocity = o.splitSystems = true;
  Decoder d = readyDecoder(o);
  BitWriter w = message(2);
  w.u(0, 2).flag(false).u(0, 10).flag(true).flags({1, 0, 0, 1, 0});
  w.u(1, 8).u(1023, 10);
  // per component: GPS block, then the GLONASS + Galileo block
  w.block({11}).block({21}); // C0
  w.block({12}).block({22}); // C1
  for (long c = 0; c < 3; ++c)
    w.block({100 + c}).block({200 + c}); // orbit
  for (long c = 0; c < 3; ++c)
    w.block({300 + c}).block({400 + c}, 0, 2); // velocity, scale 4
  w.block({1, 2, 3, 4});
  for (int i = 0; i < 6; ++i)
    w.flag(false);
  auto m = decodeOk<LowRate>(d, w.bytes());
  REQUIRE(m.sats.size() == 2);
  CHECK(m.sats[1].iod == 1023);
  CHECK(m.sats[0].clock == Near{0.11, 12e-5});
  CHECK(m.sats[1].clock == Near{0.21, 22e-5});
  CHECK(m.sats[0].orbit[2] == Approx(102 * 8e-4));
  CHECK(m.sats[1].orbit[0] == Approx(200 * 1e-4));
  CHECK(m.sats[0].velocity[1] == Approx(301e-6));
  CHECK(m.sats[1].velocity[2] == Approx(402 * 4e-6));
}

TEST_CASE("Rice scale and bin size indicators", "[corrections][rice]") {
  Decoder d = withLowRate({1, 0, 0, 0, 0});
  for (unsigned a : {0u, 1u, 3u, 7u}) {
    for (unsigned b : {0u, 1u, 3u, 6u, 12u}) {
      for (long value : {0L, 1L, -1L, 5L, -37L, 90L}) {
        BitWriter w = message(1);
        w.u(0, 10).flag(true).block({value}, 0, a, b);
        auto m = decodeOk<HighRate>(d, w.bytes());
        INFO("a " << a << " b " << b << " value " << value);
        CHECK(m.sats.at(0).clock.at(0) == Approx(value * std::ldexp(1e-4, a)));
      }
    }
  }
}

// --- ZM001 ------------------------------------------------------------------

TEST_CASE("high rate needs a low rate message", "[corrections][highrate]") {
  Decoder d = readyDecoder();
  BitWriter w = message(1);
  w.u(0, 10).flag(true).block({1, 2, 3, 4, 5});
  Result r = d.decode(w.bytes());
  CHECK(r.status == Result::PENDING);
  CHECK(r.error == "no low rate message received yet");
  decodeOk<LowRate>(d, LowRateMessage{}.bytes());
  CHECK(d.decode(w.bytes()).status == Result::OK);
}

TEST_CASE("high rate covers the low rate satellites",
          "[corrections][highrate]") {
  Decoder d = withLowRate({1, 0, 1, 0, 1});
  BitWriter w = message(1);
  w.u(25, 10).flag(true).block({10, -20, BitWriter::kInvalid});
  auto m = decodeOk<HighRate>(d, w.bytes());
  CHECK(m.time == 25);
  REQUIRE(m.sats.size() == 3);
  CHECK(m.sats[0].sat == SatId{GPS, 1});
  CHECK(m.sats[1].sat == SatId{GLO, 2});
  CHECK(m.sats[2].sat == SatId{GAL, 11});
  CHECK(m.sats[0].clock[0] == Approx(0.001));
  CHECK(m.sats[1].clock[0] == Approx(-0.002));
  CHECK(std::isnan(m.sats[2].clock[0]));
  CHECK(m.sats[0].orbit.empty());
}

TEST_CASE("high rate radial orbit", "[corrections][highrate]") {
  Decoder d = withLowRate({0, 1, 0, 0, 0});
  decodeOk<MetadataUpdate>(d, zm012(0, {highRateMeta(true)}));
  BitWriter w = message(1);
  w.u(0, 10).flag(true).block({7}).block({-9});
  auto m = decodeOk<HighRate>(d, w.bytes());
  CHECK(m.sats.at(0).orbit.at(0) == Approx(-9 * 2e-4));
}

TEST_CASE("high rate with no group selected", "[corrections][highrate]") {
  Decoder d = withLowRate();
  BitWriter w = message(1);
  w.u(0, 10).flag(false);
  CHECK(decodeOk<HighRate>(d, w.bytes()).sats.empty());
}

TEST_CASE("low rate messages replace their own groups only",
          "[corrections][groups]") {
  // two groups: {G01, G05} and {E03}
  Groups groups{{{GPS, {1, 5}}}, {{GAL, {3}}}};
  Decoder d;
  decodeOk<GroupsUpdate>(d, zm011(groups, groups));
  LowRateOptions two;
  two.groups = 2;
  decodeOk<MetadataUpdate>(
      d, zm012(0, {highRateMeta(false, 2), lowRateMeta(two)}));
  // low rate for one group: satellites without code or phase values
  auto lowRate = [&](int first, int second, std::vector<int> present,
                     std::vector<int> sys) {
    BitWriter w = message(2);
    w.u(0, 2).flag(false).u(0, 10).flag(first).flag(second).flags(present);
    std::vector<long> zero(sys.size(), 0);
    for (int s : sys)
      w.u(0, s == GPS ? 8 : 10);
    if (!sys.empty()) {
      w.block(zero).block(zero).block(zero).block(zero);
      w.block(std::vector<long>(2 * sys.size(), 0));
    }
    for (size_t i = 0; i < 3 * sys.size(); ++i)
      w.flag(false);
    return w.bytes();
  };
  auto highRateSats = [&] {
    BitWriter w = message(1);
    w.u(0, 10).flag(true).flag(true);
    // the number of values is unknown to the helper: try all
    for (size_t n = 0; n <= 3; ++n) {
      BitWriter t = w;
      if (n)
        t.block(std::vector<long>(n, 1));
      Decoder copy = d;
      Result r = copy.decode(t.bytes());
      if (r.status == Result::OK &&
          std::get<HighRate>(r.message).sats.size() == n)
        return std::get<HighRate>(r.message).sats;
    }
    return std::vector<SatHighRate>{};
  };
  decodeOk<LowRate>(d, lowRate(1, 0, {1, 1}, {GPS, GPS}));
  // the second group has not been heard of yet, so the list is unknown
  BitWriter early = message(1);
  early.u(0, 10).flag(true).flag(true).block({1, 1});
  CHECK(d.decode(early.bytes()).status == Result::PENDING);
  decodeOk<LowRate>(d, lowRate(0, 1, {1}, {GAL}));
  CHECK(highRateSats().size() == 3);
  // G01 disappears from the first group, Galileo stays
  decodeOk<LowRate>(d, lowRate(1, 0, {0, 1}, {GPS}));
  auto sats = highRateSats();
  REQUIRE(sats.size() == 2);
  CHECK(sats[0].sat == SatId{GPS, 5});
  CHECK(sats[1].sat == SatId{GAL, 3});
}

// --- lost low rate messages -------------------------------------------------

namespace {
Bytes highRateAt(int time, const std::vector<long> &clock) {
  BitWriter w = message(1);
  w.u(time, 10).flag(true).block(clock);
  return w.bytes();
}
} // namespace

TEST_CASE("dependent messages are valid within the update interval",
          "[corrections][stale]") {
  Decoder d = readyDecoder(); // 30 s low rate interval
  LowRateMessage lr;
  lr.time = 150;
  decodeOk<LowRate>(d, lr.bytes());
  const std::vector<long> five{1, 2, 3, 4, 5};
  for (int time : {150, 155, 179})
    CHECK(d.decode(highRateAt(time, five)).status == Result::OK);
  // the next interval, an earlier one, and much later
  for (int time : {180, 185, 149, 120, 600}) {
    Result r = d.decode(highRateAt(time, five));
    INFO("time " << time);
    CHECK(r.status == Result::PENDING);
    CHECK(r.error == "low rate message of this interval not received");
  }
}

TEST_CASE("a lost low rate message must not shift satellites",
          "[corrections][stale]") {
  // The satellites changed in the lost message, their number did not: only the
  // time tag shows that the old list must not be used.
  Decoder d = readyDecoder();
  LowRateMessage old;
  old.present = {1, 1, 0, 0, 0};
  decodeOk<LowRate>(d, old.bytes());
  CHECK(d.decode(highRateAt(35, {1, 2})).status == Result::PENDING);
  BitWriter iono = message(3);
  iono.u(30, 10).pc(0, 4).u(0, 3).flag(true);
  decodeOk<GridUpdate>(d, zm013({{1, 0}}));
  iono.flag(false).block({1, 1}).flag(false).block({1, 1});
  CHECK(d.decode(iono.bytes()).status == Result::PENDING);
  BitWriter regional = message(5);
  regional.u(30, 10).flag(true).block({1, 2}).block({1, 2, 3, 4});
  CHECK(d.decode(regional.bytes()).status == Result::PENDING);
}

TEST_CASE("validity wraps with the 15 minute time tag",
          "[corrections][stale]") {
  Decoder d = readyDecoder();
  LowRateMessage lr;
  lr.time = 885;
  lr.present = {1, 0, 0, 0, 0};
  decodeOk<LowRate>(d, lr.bytes());
  CHECK(d.decode(highRateAt(899, {1})).status == Result::OK);
  CHECK(d.decode(highRateAt(14, {1})).status == Result::OK);
  CHECK(d.decode(highRateAt(15, {1})).status == Result::PENDING);
}

// --- ZM003 / ZM004 ----------------------------------------------------------

TEST_CASE("gridded corrections need the matching grid", "[corrections][grid]") {
  Decoder d = withLowRate();
  BitWriter w = gridIonoHeader(1, 2);
  CHECK(d.decode(w.bytes()).status == Result::PENDING);
  decodeOk<GridUpdate>(d, zm013({{1, 1}})); // wrong IOD
  Result r = d.decode(w.bytes());
  CHECK(r.status == Result::PENDING);
  CHECK(r.error == "grid definition not yet received");
}

TEST_CASE("gridded ionosphere per satellite", "[corrections][grid]") {
  Decoder d = withLowRate({1, 0, 0, 1, 0});
  decodeOk<GridUpdate>(d, zm013({{1, 0}}));
  BitWriter w = gridIonoHeader();
  w.flag(false).block({10, -20});
  w.flag(false).block({30, BitWriter::kInvalid}, 0, 1);
  auto m = decodeOk<GridIono>(d, w.bytes());
  CHECK(m.time == 23);
  CHECK(m.gridId == 1);
  REQUIRE(m.sats.size() == 2);
  CHECK(m.sats[0].sat == SatId{GPS, 1});
  CHECK(m.sats[0].values == Near{0.010, -0.020});
  CHECK(m.sats[1].values[0] == Approx(0.060));
  CHECK(std::isnan(m.sats[1].values[1]));
}

TEST_CASE("gridded data predictor", "[corrections][grid][predictor]") {
  Decoder d = withLowRate({1, 0, 0, 0, 0});
  decodeOk<GridUpdate>(d, predictorGrid(6));
  BitWriter w = gridIonoHeader();
  // first value in its own block, then the differences
  w.flag(true).block({1000}).block({10, -5, 2, 3, -4});
  auto m = decodeOk<GridIono>(d, w.bytes());
  // x0 = 1000
  // x1 = x0 + 10, x2 = x0 - 5
  // x3 = (x2 + x1 - x0) + 2
  // x4 = (x3 + x2 - x1) + 3
  // x5 = (x4 + x3 - x2) - 4
  CHECK(m.sats[0].values == Near{1.000, 1.010, 0.995, 1.007, 0.995, 1.003});
}

TEST_CASE("predictor with leading and inner invalid values",
          "[corrections][grid][predictor]") {
  Decoder d = withLowRate({1, 0, 0, 0, 0});
  decodeOk<GridUpdate>(d, predictorGrid(6));
  const long x = BitWriter::kInvalid;
  BitWriter w = gridIonoHeader();
  w.flag(true).block({x}).block({500, x, 7, x, 1});
  auto v = decodeOk<GridIono>(d, w.bytes()).sats[0].values;
  CHECK(std::isnan(v[0]));
  CHECK(v[1] == Approx(0.500)); // first valid value is absolute
  CHECK(std::isnan(v[2]));      // its stand-in is the prediction, 500
  // the parallelogram starts three points after the first valid one (here at
  // point 4), so point 3 is still predicted by that first value
  CHECK(v[3] == Approx(0.507));
  CHECK(std::isnan(v[4]));
  // x4 stand-in = x3 + x2 - x1 = 507; x5 = (x4 + x3 - x2) + 1
  CHECK(v[5] == Approx(0.515));
}

TEST_CASE("predictor with nothing valid", "[corrections][grid][predictor]") {
  Decoder d = withLowRate({1, 0, 0, 0, 0});
  decodeOk<GridUpdate>(d, predictorGrid(4));
  const long x = BitWriter::kInvalid;
  BitWriter w = gridIonoHeader();
  w.flag(true).block({x}).block({x, x, x});
  auto m = decodeOk<GridIono>(d, w.bytes());
  for (double v : m.sats[0].values)
    CHECK(std::isnan(v));
}

TEST_CASE("predictor requires indices in the grid",
          "[corrections][grid][predictor]") {
  Decoder d = withLowRate({1, 0, 0, 0, 0});
  // a four point grid without predictor points
  BitWriter g = message(13);
  g.pc(3, 8).pc(1, 4).pc(0, 4).u(0, 3).pc(4, 2).u(1, 8).pc(0, 4);
  g.pc(3, 5).pc(20, 4).rice(900000, 20).rice(150000, 20);
  g.pc(10, 4).rice(1000, 10).rice(0, 10);
  g.rice(0, 10).rice(0, 10).rice(0, 10).rice(0, 10);
  g.flags({1, 1, 1, 1, 0, 0, 0, 0}).flag(false).flag(false);
  decodeOk<GridUpdate>(d, g.bytes());
  BitWriter w = gridIonoHeader();
  w.flag(true).block({1}).block({1, 1, 1});
  CHECK(d.decode(w.bytes()).error == "grid has no predictor points");
}

TEST_CASE("each chain has its own block", "[corrections][grid]") {
  Decoder d = withLowRate();
  BitWriter g = message(13);
  g.pc(3, 8).pc(1, 4).pc(0, 4).u(0, 3).pc(4, 2).u(1, 8).pc(1, 4);
  for (int chain = 0; chain < 2; ++chain)
    g.pc(0, 5)
        .pc(20, 4)
        .rice(900000, 20)
        .rice(150000, 20)
        .pc(0, 4)
        .flag(false)
        .flag(false);
  decodeOk<GridUpdate>(d, g.bytes());
  BitWriter w = message(4);
  w.u(0, 10).pc(0, 4).u(0, 3);
  w.flag(false).block({3}).flag(false).block({4}, 0, 2);
  auto m = decodeOk<GridTropo>(d, w.bytes());
  REQUIRE(m.components.size() == 1);
  CHECK(m.components.at(WET) == Near{3 * 2e-5, 4 * 8e-5});
}

TEST_CASE("gridded troposphere with all components", "[corrections][grid]") {
  Decoder d = readyDecoder();
  decodeOk<MetadataUpdate>(d, zm012(0, {gridTropoMeta(7)}));
  decodeOk<GridUpdate>(d, zm013({{3, 0}}));
  BitWriter w = message(4);
  w.u(7, 10).pc(2, 4).u(0, 3);
  for (long c = 0; c < 3; ++c)
    w.flag(false).block({c + 1, -c - 1});
  // does not depend on any satellite
  auto m = decodeOk<GridTropo>(d, w.bytes());
  REQUIRE(m.components.size() == 3);
  for (int c = 0; c < 3; ++c)
    CHECK(m.components.at(c)[1] == Approx(-(c + 1) * (c + 1) * 1e-5));
}

// --- ZM005 ------------------------------------------------------------------

TEST_CASE("regional ionosphere coefficient order", "[corrections][regiono]") {
  Decoder d = withLowRate({1, 0, 0, 1, 1});
  BitWriter w = message(5);
  w.u(29, 10).flag(true);
  w.block({10, 20, 30});             // a00 of three satellites
  w.block({11, 21, 31, 12, 22, 32}); // a01 of all, then a10 of all
  auto m = decodeOk<RegIono>(d, w.bytes());
  CHECK(m.time == 29);
  REQUIRE(m.sats.size() == 3);
  for (int s = 0; s < 3; ++s)
    for (int c = 0; c < 3; ++c)
      CHECK(m.sats[s].values[c] == Approx((10 * (s + 1) + c) * 0.001));
}

TEST_CASE("regional ionosphere with second order terms",
          "[corrections][regiono]") {
  for (int n = 4; n <= 6; ++n) {
    Decoder d = withLowRate({1, 0, 0, 0, 0});
    // block 1: orders 0 and 2, block 2: order 1
    decodeOk<MetadataUpdate>(d, zm012(0, {regIonoMeta(n, {5, 2})}));
    std::vector<long> first{100};
    for (int c = 3; c < n; ++c)
      first.push_back(100 + c);
    BitWriter w = message(5);
    w.u(0, 10).flag(true).block(first).block({101, 102});
    auto m = decodeOk<RegIono>(d, w.bytes());
    REQUIRE(m.sats[0].values.size() == static_cast<size_t>(n));
    for (int c = 0; c < n; ++c)
      CHECK(m.sats[0].values[c] == Approx((100 + c) * 0.001));
  }
}

TEST_CASE("regional ionosphere constant term only", "[corrections][regiono]") {
  Decoder d = withLowRate({0, 0, 1, 0, 0});
  decodeOk<MetadataUpdate>(d, zm012(0, {regIonoMeta(1, {1})}));
  BitWriter w = message(5);
  w.u(0, 10).flag(true).block({-1234});
  auto m = decodeOk<RegIono>(d, w.bytes());
  CHECK(m.sats.at(0).values == Near{-1.234});
}

// --- ZM006 ------------------------------------------------------------------

TEST_CASE("global VTEC puts the quotient before the sign",
          "[corrections][vtec]") {
  Decoder d = readyDecoder();
  decodeOk<MetadataUpdate>(d, zm012(0, {vtecMeta(3)}));
  BitWriter w = message(6);
  w.u(5, 10).flag(true).pc(4, 3, 1); // bin size 10 + 4
  w.rice(203666, 14, true).rice(-17, 14, true).invalid(14, true);
  auto m = decodeOk<Vtec>(d, w.bytes());
  CHECK(m.time == 5);
  REQUIRE(m.coef.size() == 3);
  CHECK(m.coef[0] == Approx(20.3666));
  CHECK(m.coef[1] == Approx(-0.0017));
  CHECK(std::isnan(m.coef[2]));
}

TEST_CASE("global VTEC flagged as unavailable", "[corrections][vtec]") {
  Decoder d = readyDecoder();
  BitWriter w = message(6);
  w.u(5, 10).flag(false);
  CHECK(decodeOk<Vtec>(d, w.bytes()).coef.empty());
}

// --- ZM007 ------------------------------------------------------------------

TEST_CASE("regional troposphere", "[corrections][tropo]") {
  Decoder d = readyDecoder();
  BitWriter w = message(7);
  w.u(75, 10).pc(0, 8);
  w.block({-33}).block({-1, 2});
  w.flag(false);
  auto m = decodeOk<RegTropo>(d, w.bytes());
  CHECK(m.time == 75);
  REQUIRE(m.regions.size() == 1);
  const RegionTropo &r = m.regions[0];
  CHECK(r.id == 1);
  CHECK(r.coef[DRY] == Near{-33e-5});
  CHECK(r.coef[WET].empty());
  CHECK(r.coef[TOTAL].empty());
  CHECK(r.mapping == Near{-1e-6, 2e-6});
}

TEST_CASE("regional troposphere with two regions", "[corrections][tropo]") {
  Decoder d = readyDecoder();
  decodeOk<MetadataUpdate>(
      d, zm012(0, {regTropoMeta({simpleRegion(1), simpleRegion(2)})}));
  BitWriter w = message(7);
  w.u(0, 10);
  w.pc(1, 8).block({2}).block({0, 0}).flag(true);
  w.pc(0, 8).block({1}).block({0, 0}).flag(false);
  auto m = decodeOk<RegTropo>(d, w.bytes());
  REQUIRE(m.regions.size() == 2);
  CHECK(m.regions[0].id == 2);
  CHECK(m.regions[1].id == 1);
}

TEST_CASE("troposphere region without metadata", "[corrections][tropo]") {
  Decoder d = readyDecoder();
  BitWriter w = message(7);
  w.u(0, 10).pc(5, 8);
  CHECK(d.decode(w.bytes()).error == "troposphere region without metadata");
}

TEST_CASE("troposphere polynomial layout", "[corrections][tropo]") {
  // horizontal order 2 (6 terms), height order 1, blocks for orders {0,2} and
  // {1}; once interleaved and once separated by height
  for (bool separate : {false, true}) {
    BitWriter region;
    region.pc(0, 8).sint(0, 11).sint(0, 12).sint(0, 14).pc(0, 8).pc(0, 8);
    region.mask(1u << TOTAL, 16);
    region.pc(2, 2).pc(1, 2).pc(1, 8);
    region.pc(2, 2, 1, 5).mask(5, 3).pc(0, 2, 1, 5).mask(2, 3).pc(0, 2, 1, 5);
    region.flag(separate);
    Decoder d = readyDecoder();
    decodeOk<MetadataUpdate>(d, zm012(0, {regTropoMeta({region})}));

    // value = 100 * k + index within one height order
    BitWriter w = message(7);
    w.u(0, 10).pc(0, 8);
    if (separate) {
      for (long k = 0; k < 2; ++k) {
        w.block({100 * k, 100 * k + 3, 100 * k + 4, 100 * k + 5});
        w.block({100 * k + 1, 100 * k + 2});
      }
    } else {
      w.block({0, 3, 4, 5, 100, 103, 104, 105});
      w.block({1, 2, 101, 102});
    }
    w.flag(false);
    auto m = decodeOk<RegTropo>(d, w.bytes());
    const auto &c = m.regions[0].coef[TOTAL];
    INFO("separate " << separate);
    REQUIRE(c.size() == 12);
    for (int k = 0; k < 2; ++k)
      for (int i = 0; i < 6; ++i)
        CHECK(c[k * 6 + i] == Approx((100 * k + i) * 1e-5));
  }
}
