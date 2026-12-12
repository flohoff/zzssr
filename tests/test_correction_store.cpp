/// Time ordering of corrections and continuity of phase biases.

#include "osr/correction_store.hpp"
#include "support_eph.hpp"

using namespace testing;
using Catch::Approx;
using osr::CorrectionStore;

namespace {

const ssrz::SatId kSat{ssrz::GPS, 5};

ssrz::Metadata metadata(int interval = 30, int range = 10) {
  ssrz::Metadata m;
  ssrz::LowRateMeta low;
  low.timing = {{interval, 0, 1}};
  low.iodBits[ssrz::GPS] = 8;
  low.phaseRange = range;
  m.lowRate = low;
  return m;
}

/// Low rate message for G05 with clock `clock` and one phase bias.
ssrz::LowRate lowRate(int tag, double clock, double phase = 1.0,
                      int discontinuity = 0) {
  ssrz::SatLowRate s;
  s.sat = kSat;
  s.iod = 30;
  s.clock = {clock};
  s.orbit = {0, 0, 0};
  s.phase = {{0, phase, discontinuity}};
  ssrz::LowRate m;
  m.time = tag;
  m.sats = {s};
  return m;
}

ssrz::HighRate highRate(int tag, double clock) {
  ssrz::HighRate m;
  m.time = tag;
  m.sats = {{kSat, {clock}, {}}};
  return m;
}

/// A store that knows the time: interval starting at second 59400.
CorrectionStore timed() {
  CorrectionStore s;
  s.setReference(at(59400));
  return s;
}

} // namespace

TEST_CASE("corrections are dropped until the time is known", "[store]") {
  CorrectionStore s;
  s.add(lowRate(150, 1), metadata());
  s.add(highRate(150, 1), metadata());
  CHECK(s.lowRates(kSat).empty());
  CHECK(s.highRates(kSat).empty());
  CHECK_FALSE(s.reference());
}

TEST_CASE("the time tag message sets the time", "[store]") {
  CorrectionStore s;
  s.add(ssrz::TimeTag{2, -1, 135}, metadata()); // ambiguous form: ignored
  CHECK_FALSE(s.reference());
  s.add(ssrz::TimeTag{6, 2447, 59535}, metadata());
  REQUIRE(s.reference());
  s.add(lowRate(150, 1), metadata());
  REQUIRE(s.lowRates(kSat).size() == 1);
  CHECK(s.lowRates(kSat)[0].time == at(59550));
  CHECK(s.lowRates(kSat)[0].interval == 30);
  CHECK(s.lowRates(kSat)[0].iodBits == 8);
}

TEST_CASE("low rate corrections need their metadata", "[store]") {
  CorrectionStore s = timed();
  s.add(lowRate(150, 1), ssrz::Metadata{});
  CHECK(s.lowRates(kSat).empty());
}

TEST_CASE("other messages are ignored", "[store]") {
  CorrectionStore s = timed();
  s.add(ssrz::Vtec{}, metadata());
  s.add(std::monostate{}, metadata());
  CHECK(s.lowRates(kSat).empty());
}

TEST_CASE("low rate selection by time", "[store]") {
  CorrectionStore s = timed();
  s.add(lowRate(150, 1), metadata());
  s.add(lowRate(180, 2), metadata());
  CHECK_FALSE(s.lowRate(kSat, at(59549)));
  CHECK(s.lowRate(kSat, at(59550))->data.clock[0] == 1);
  CHECK(s.lowRate(kSat, at(59579.9))->data.clock[0] == 1);
  CHECK(s.lowRate(kSat, at(59580))->data.clock[0] == 2);
  CHECK(s.lowRate(kSat, at(59700))->data.clock[0] == 2);
  CHECK_FALSE(s.lowRate(kSat, at(59701))); // older than 120 s
  CHECK(s.lowRate(kSat, at(59701), 200));
  CHECK_FALSE(s.lowRate({ssrz::GPS, 6}, at(59600)));
}

TEST_CASE("late and repeated low rate messages", "[store]") {
  CorrectionStore s = timed();
  s.add(lowRate(180, 2), metadata());
  s.add(lowRate(150, 1), metadata()); // out of order
  s.add(lowRate(180, 9), metadata()); // repetition of the newest
  const auto &list = s.lowRates(kSat);
  REQUIRE(list.size() == 2);
  CHECK(list[0].data.clock[0] == 1);
  CHECK(list[1].data.clock[0] == 2);
}

TEST_CASE("history is limited", "[store]") {
  CorrectionStore s;
  for (int i = 0; i < 40; ++i) {
    s.setReference(at(59400 + 30 * i));
    s.add(lowRate((30 * i) % 900, i), metadata());
    s.add(highRate((30 * i) % 900, i), metadata());
  }
  CHECK(s.lowRates(kSat).size() == 11); // 300 s of 30 s intervals
  CHECK(s.highRates(kSat).size() == 11);
  CHECK(s.lowRates(kSat).back().data.clock[0] == 39);
}

TEST_CASE("a satellite that is no longer sent is forgotten", "[store]") {
  CorrectionStore s;
  ssrz::LowRate other = lowRate(0, 1);
  other.sats[0].sat = {ssrz::GPS, 6};
  s.setReference(at(59400));
  s.add(lowRate(0, 1), metadata());
  s.add(highRate(0, 1), metadata());
  s.add(other, metadata());
  CHECK(s.satellites().size() == 2);
  // G06 keeps coming, G05 stops
  for (int i = 1; i <= 11; ++i) {
    s.setReference(at(59400 + 30 * i));
    other.time = 30 * i;
    s.add(other, metadata());
  }
  REQUIRE(s.satellites().size() == 1);
  CHECK(s.satellites()[0].id == 6);
  CHECK(s.highRates(kSat).empty());
}

TEST_CASE("high rate values belong to one low rate interval", "[store]") {
  CorrectionStore s = timed();
  s.add(lowRate(150, 1), metadata());
  s.add(highRate(150, 0.1), metadata());
  s.add(highRate(175, 0.2), metadata());
  s.add(highRate(180, 0.3), metadata()); // its low rate set was lost
  const osr::LowRateEntry &low = *s.lowRate(kSat, at(59550));
  CHECK(s.highRate(low, at(59550))->data.clock[0] == 0.1);
  CHECK(s.highRate(low, at(59574))->data.clock[0] == 0.1);
  CHECK(s.highRate(low, at(59575))->data.clock[0] == 0.2);
  CHECK(s.highRate(low, at(59600))->data.clock[0] == 0.2); // not 0.3
  CHECK_FALSE(s.highRate(low, at(59549)));
}

TEST_CASE("no high rate value yet", "[store]") {
  CorrectionStore s = timed();
  s.add(highRate(145, 0.1), metadata()); // previous interval
  s.add(lowRate(150, 1), metadata());
  CHECK_FALSE(s.highRate(*s.lowRate(kSat, at(59560)), at(59560)));
}

TEST_CASE("phase bias overflow is unwrapped", "[store][phase]") {
  CorrectionStore s = timed();
  // drifting downwards through the lower end of the range, then back
  const double sent[] = {0.092, 9.982, 9.91, 9.99, 0.05};
  const double expect[] = {0.092, -0.018, -0.09, -0.01, 0.05};
  for (int i = 0; i < 5; ++i)
    s.add(lowRate(150 + 30 * i, 0, sent[i], i), metadata());
  const auto &list = s.lowRates(kSat);
  for (int i = 0; i < 5; ++i) {
    CHECK(list[i].phase.at(0).cycles == Approx(expect[i]));
    CHECK(list[i].phase.at(0).slips == 0);
  }
}

TEST_CASE("phase bias unwraps over several ranges", "[store][phase]") {
  CorrectionStore s = timed();
  for (int i = 0; i < 100; ++i) {
    s.setReference(at(59400 + 30 * i));
    s.add(lowRate((30 * i) % 900, 0, std::fmod(0.2 * i, 2.0)), metadata(30, 2));
  }
  CHECK(s.lowRates(kSat).back().phase[0].cycles == Approx(0.2 * 99));
  CHECK(s.lowRates(kSat).back().phase[0].slips == 0);
}

TEST_CASE("an announced jump of a phase bias is a slip", "[store][phase]") {
  CorrectionStore s = timed();
  s.add(lowRate(150, 0, 1.0, 0), metadata());
  s.add(lowRate(180, 0, 1.2, 0), metadata());
  s.add(lowRate(210, 0, 4.0, 4), metadata()); // counter rises
  s.add(lowRate(240, 0, 4.1, 3), metadata()); // and then decays
  const auto &list = s.lowRates(kSat);
  CHECK(list[1].phase[0].slips == 0);
  CHECK(list[2].phase[0].slips == 1);
  CHECK(list[2].phase[0].cycles == 4.0); // starts over with the sent value
  CHECK(list[3].phase[0].slips == 1);
}

TEST_CASE("an unannounced step is not a slip", "[store][phase]") {
  // as seen in real data: 0.3 cycles on all signals, counter unchanged
  CorrectionStore s = timed();
  s.add(lowRate(150, 0, 8.666, 0), metadata());
  s.add(lowRate(180, 0, 8.370, 0), metadata());
  CHECK(s.lowRates(kSat)[1].phase[0].slips == 0);
  CHECK(s.lowRates(kSat)[1].phase[0].cycles == Approx(8.370));
}

TEST_CASE("a long gap breaks phase continuity", "[store][phase]") {
  CorrectionStore s = timed();
  s.add(lowRate(150, 0, 1.0), metadata());
  s.add(lowRate(270, 0, 1.0), metadata()); // 120 s: still fine
  s.add(lowRate(420, 0, 1.0), metadata()); // 150 s
  CHECK(s.lowRates(kSat)[1].phase[0].slips == 0);
  CHECK(s.lowRates(kSat)[2].phase[0].slips == 1);
}

TEST_CASE("phase biases are tracked per satellite and signal",
          "[store][phase]") {
  CorrectionStore s = timed();
  ssrz::LowRate first = lowRate(150, 0, 9.9);
  first.sats[0].phase.push_back({11, 5.0, 0});
  ssrz::SatLowRate other = first.sats[0];
  other.sat = {ssrz::GPS, 6};
  other.phase = {{0, 3.0, 0}};
  first.sats.push_back(other);
  s.add(first, metadata());
  ssrz::LowRate second = first;
  second.time = 180;
  second.sats[0].phase = {{0, 0.1, 0}, {11, 5.1, 0}};
  s.add(second, metadata());
  const auto &g5 = s.lowRates(kSat)[1].phase;
  CHECK(g5[0].cycles == Approx(10.1));
  CHECK(g5[1].cycles == Approx(5.1));
  CHECK(s.lowRates({ssrz::GPS, 6})[1].phase[0].cycles == Approx(3.0));
}
