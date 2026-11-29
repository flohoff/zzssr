/// Satellite groups, metadata blocks, leap seconds and stream information.

#include "support.hpp"

using namespace ssrz;
using namespace testing;
using Catch::Approx;

TEST_CASE("satellite groups in list mode", "[metadata][groups]") {
  Decoder d;
  CHECK(d.groups() == nullptr);
  Groups low{{{GPS, {2, 3, 7}}, {BDS, {63}}}, {{GAL, {1}}}};
  Groups high{{{GLO, {24}}}};
  decodeOk<GroupsUpdate>(d, zm011(low, high));
  REQUIRE(d.groups());
  CHECK(d.groups()->lowRate ==
        std::vector<std::vector<SatId>>{
            {{GPS, 2}, {GPS, 3}, {GPS, 7}, {BDS, 63}}, {{GAL, 1}}});
  CHECK(d.groups()->highRate == std::vector<std::vector<SatId>>{{{GLO, 24}}});
}

TEST_CASE("satellite group of whole systems (mode 6)", "[metadata][groups]") {
  BitWriter w = message(11);
  w.pc(1, 8).u(1, 5).mask(kG | 1u << BDS, 16).u(3, 7).u(2, 7).u(6, 4);
  w.u(0, 5);
  Decoder d;
  decodeOk<GroupsUpdate>(d, w.bytes());
  CHECK(d.groups()->lowRate[0] ==
        std::vector<SatId>{{GPS, 1}, {GPS, 2}, {GPS, 3}, {BDS, 1}, {BDS, 2}});
  CHECK(d.groups()->highRate.empty());
}

TEST_CASE("unsupported group definitions are errors", "[metadata][groups]") {
  Decoder d;
  BitWriter mode = message(11);
  mode.pc(1, 8).u(1, 5).mask(kG, 16).u(3, 7).u(5, 4).u(0, 5);
  CHECK(d.decode(mode.bytes()).status == Result::ERROR);
  BitWriter tag = message(11);
  tag.pc(3, 8).u(0, 5).u(0, 5);
  Result r = d.decode(tag.bytes());
  CHECK(r.status == Result::ERROR);
  CHECK(r.error == "unsupported ZM011 tag");
  CHECK(d.groups() == nullptr);
}

TEST_CASE("metadata needs the satellite groups first", "[metadata]") {
  Decoder d;
  Result r = d.decode(zm012(0, standardMeta()));
  CHECK(r.number == 12);
  CHECK(r.status == Result::PENDING);
  CHECK(d.metadata().iod == -1);
  CHECK_FALSE(d.metadata().highRate);
}

TEST_CASE("high rate metadata", "[metadata]") {
  Decoder d = readyDecoder();
  const auto &m = d.metadata().highRate;
  REQUIRE(m);
  REQUIRE(m->timing.size() == 1);
  CHECK(m->timing[0].interval == 5);
  CHECK(m->timing[0].groups == 1);
  CHECK(m->clock.resolution == Near{1e-4});
  REQUIRE(m->clock.blocks.size() == 1);
  CHECK(m->clock.blocks[0].systems == (kG | kR | kE));
  CHECK(m->orbit.resolution.empty());
}

TEST_CASE("low rate metadata", "[metadata]") {
  LowRateOptions o;
  o.secondClock = true;
  o.velocity = true;
  o.splitSystems = true;
  Decoder d = readyDecoder(o);
  const auto &m = d.metadata().lowRate;
  REQUIRE(m);
  CHECK(m->iodBits[GPS] == 8);
  CHECK(m->iodBits[GLO] == 7);
  CHECK(m->iodBits[GAL] == 10);
  CHECK(m->iodBits[BDS] == 0);
  CHECK(m->clock.resolution == Near{0.01, 1e-5});
  CHECK(m->orbit.resolution == Near{1e-4, 4e-4, 8e-4});
  CHECK(m->velocity.resolution.size() == 3);
  CHECK(m->velocity.resolution[0] == Approx(1e-6));
  REQUIRE(m->clock.blocks.size() == 2);
  CHECK(m->clock.blocks[0].systems == kG);
  CHECK(m->clock.blocks[0].p0.size() == 2);
  CHECK(m->codeResolution == Approx(1e-4));
  REQUIRE(m->codeBlocks.size() == 1);
  CHECK(m->codeBlocks[0].signals[GPS] == (1u << G2W | 1u << G5Q));
  CHECK(m->codeReference[GAL] == 1u << E1C);
  CHECK(m->phaseSignals[GLO] == (1u << R1C | 1u << R2P | 1u << R2C));
  CHECK(m->phaseRange == 10);
  CHECK(m->phaseBits == 16);
  CHECK(m->phaseOverflowBits == 4);
}

TEST_CASE("atmosphere metadata", "[metadata]") {
  Decoder d = readyDecoder();
  const Metadata &m = d.metadata();
  REQUIRE(m.gridIono);
  CHECK(m.gridIono->resolution == Approx(0.001));
  REQUIRE(m.gridTropo);
  CHECK(m.gridTropo->components == 1u << WET);
  CHECK(m.gridTropo->resolution[WET] == Approx(2e-5));
  CHECK(m.gridTropo->model.id == 6);
  CHECK(m.gridTropo->model.ints == std::vector<int32_t>{1, 2, 0, 0, 0});
  REQUIRE(m.regIono);
  CHECK(m.regIono->model.ints[0] == 3);
  CHECK(m.regIono->model.floats ==
        std::vector<float>{450.f, 53.f, 10.f, 100.f});
  REQUIRE(m.regIono->blocks.size() == 2);
  CHECK(m.regIono->blocks[1].mask == std::vector<bool>{false, true});
  REQUIRE(m.vtec);
  CHECK(m.vtec->resolution == Approx(1e-4));
  CHECK(m.vtec->encoder == 1);
}

TEST_CASE("troposphere region metadata", "[metadata]") {
  Decoder d = readyDecoder();
  const auto &m = d.metadata().regTropo;
  REQUIRE(m);
  REQUIRE(m->timing.size() == 1);
  CHECK(m->timing[0].interval == 30);
  CHECK(m->timing[0].groups == 1);
  REQUIRE(m->regions.size() == 1);
  const TropoRegionMeta &r = m->regions[0];
  CHECK(r.id == 1);
  CHECK(r.lat == Approx(53.0));
  CHECK(r.lon == Approx(-10.0)); // sign and magnitude
  CHECK(r.height == 100);
  CHECK(r.horizontalScale == Approx(700e3));
  CHECK(r.verticalScale == Approx(2000));
  CHECK(r.components == (1u << DRY | 1u << MAPPING));
  CHECK(r.coef[DRY].resolution == Approx(1e-5));
  CHECK_FALSE(r.coef[DRY].separateHeights);
  CHECK(r.mappingHorizontal == 1);
  CHECK(r.mappingMaxElevation == 20);
  CHECK(r.mappingResolution == Approx(1e-6));
  CHECK(r.mappingBlocks.at(0).mask.size() == 2);
}

TEST_CASE("several troposphere regions", "[metadata]") {
  Decoder d = readyDecoder();
  decodeOk<MetadataUpdate>(
      d, zm012(0, {regTropoMeta({simpleRegion(1), simpleRegion(2)})}));
  REQUIRE(d.metadata().regTropo->regions.size() == 2);
  CHECK(d.metadata().regTropo->regions[1].id == 2);
  CHECK(d.metadata().regTropo->timing[0].groups == 3);
}

TEST_CASE("blocks of one IOD accumulate", "[metadata]") {
  Decoder d = readyDecoder();
  decodeOk<MetadataUpdate>(d, zm012(1, {highRateMeta()}));
  CHECK(d.metadata().iod == 1);
  decodeOk<MetadataUpdate>(d, zm012(1, {vtecMeta()}));
  CHECK(d.metadata().highRate);
  CHECK(d.metadata().vtec);
}

TEST_CASE("a new IOD discards all old blocks", "[metadata]") {
  Decoder d = readyDecoder();
  decodeOk<MetadataUpdate>(d, zm012(2, {vtecMeta()}));
  CHECK(d.metadata().iod == 2);
  CHECK(d.metadata().vtec);
  CHECK_FALSE(d.metadata().highRate);
  CHECK_FALSE(d.metadata().lowRate);
  CHECK_FALSE(d.metadata().regTropo);
}

TEST_CASE("unknown metadata blocks are skipped", "[metadata]") {
  Decoder d = readyDecoder();
  BitWriter unknown;
  for (int i = 0; i < 200; ++i)
    unknown.flag(i % 3 == 0);
  decodeOk<MetadataUpdate>(d,
                           zm012(1, {metaBlock(1, 25, unknown), vtecMeta(4),
                                     metaBlock(7, 99, BitWriter().u(5, 3))}));
  CHECK(d.metadata().vtec->model.ints[0] == 4);
}

TEST_CASE("groups and leap second inside ZM012", "[metadata]") {
  BitWriter groups;
  groups.u(1, 5);
  satGroup(groups, {{GPS, {1}}});
  groups.u(0, 5);
  BitWriter leap;
  leap.pc(1, 5).u(0, 4).sint(0, 4).u(1, 2);
  Decoder d;
  decodeOk<MetadataUpdate>(
      d, zm012(0, {metaBlock(1, 11, groups), metaBlock(1, 24, leap)}));
  REQUIRE(d.groups());
  CHECK(d.groups()->lowRate.size() == 1);
}

TEST_CASE("wrong metadata block size is detected", "[metadata]") {
  Decoder d = readyDecoder();
  for (int delta : {-1, 1}) {
    // a VTEC block announcing one bit less or more than it has
    BitWriter content;
    content.u(60, 6).u(0, 6);
    model(content, 4, {1, 1, 0, 0}, {0.f, 450.f});
    content.pc(1, 2, 1).pc(10, 8);
    BitWriter block;
    block.pc(3, 8).pc(6, 8).u(content.size() + delta, 13).append(content);
    block.u(0, 1);
    Result r = d.decode(zm012(1, {block}));
    CHECK(r.status == Result::ERROR);
    CHECK(r.error.find("block 6 size mismatch") != std::string::npos);
  }
  CHECK(d.metadata().iod == 0); // nothing was applied
}

TEST_CASE("oversized metadata block is detected", "[metadata]") {
  Decoder d = readyDecoder();
  BitWriter block;
  block.pc(1, 8).pc(99, 8).u(8000, 13);
  Result r = d.decode(zm012(0, {block}));
  CHECK(r.status == Result::ERROR);
  CHECK(r.error == "metadata block too long");
}

TEST_CASE("unsupported metadata tags are errors", "[metadata]") {
  for (int type : {1, 2, 3, 4, 5, 6, 7, 11, 24}) {
    Decoder d = readyDecoder();
    Result r = d.decode(zm012(0, {metaBlock(9, type, BitWriter().u(0, 8))}));
    INFO("block type " << type);
    CHECK(r.status == Result::ERROR);
    CHECK(r.error == "unsupported metadata block tag");
  }
}

TEST_CASE("unsupported metadata variants are errors", "[metadata]") {
  Decoder d = readyDecoder();
  // global satellite ionosphere in the low rate block
  BitWriter vtec;
  vtec.u(60, 6).u(0, 6);
  model(vtec, 4, {1, 1, 0, 0});
  vtec.pc(0, 2, 1).pc(10, 8); // encoder type "none"
  CHECK(d.decode(zm012(0, {metaBlock(3, 6, vtec)})).error ==
        "unsupported VTEC encoder");
  CHECK(d.decode(zm012(0, {regIonoMeta(2)})).error ==
        "unsupported ionosphere polynomial");
  CHECK(d.decode(zm012(0, {gridTropoMeta(1u << 4)})).error ==
        "unsupported troposphere component");
}

TEST_CASE("leap second message", "[metadata][leap]") {
  auto leap = [](int years, int month, int current, int sign, int magnitude) {
    BitWriter w = message(24);
    w.pc(1, 8).pc(years, 5).u(month - 1, 4).sint(current, 4);
    w.u(sign, 1).u(magnitude, 1);
    return w.bytes();
  };
  Decoder d;
  auto l = decodeOk<LeapSecond>(d, leap(3, 6, 0, 0, 1));
  CHECK(l.year == 2026);
  CHECK(l.month == 6);
  CHECK(l.current == 18);
  CHECK(l.change == 1);
  CHECK(decodeOk<LeapSecond>(d, leap(0, 12, 1, 1, 1)).change == -1);
  CHECK(decodeOk<LeapSecond>(d, leap(0, 12, -2, 0, 0)).current == 16);
  CHECK(decodeOk<LeapSecond>(d, leap(0, 12, 0, 0, 0)).change == 0);
  // negative zero withdraws the announcement
  CHECK_FALSE(decodeOk<LeapSecond>(d, leap(0, 12, 0, 1, 0)).change);
}

TEST_CASE("time tags of all types", "[metadata][time]") {
  struct Case {
    int type, bits, raw, seconds;
  };
  Decoder d;
  for (Case c : {Case{0, 7, 119, 3570}, Case{1, 10, 719, 3595},
                 Case{2, 10, 899, 899}, Case{3, 12, 3599, 3599},
                 Case{4, 17, 86399, 86399}, Case{5, 20, 604799, 604799}}) {
    BitWriter w = message(9);
    w.pc(c.type, 2, 1).u(c.raw, c.bits);
    auto t = decodeOk<TimeTag>(d, w.bytes());
    CHECK(t.type == c.type);
    CHECK(t.seconds == c.seconds);
    CHECK(t.week == -1);
  }
  BitWriter full = message(9);
  full.pc(6, 2, 1).u(2447, 12).u(59535, 20);
  auto t = decodeOk<TimeTag>(d, full.bytes());
  CHECK(t.week == 2447);
  CHECK(t.seconds == 59535);
  BitWriter unknown = message(9);
  unknown.pc(7, 2, 1);
  CHECK(d.decode(unknown.bytes()).status == Result::ERROR);
}

TEST_CASE("stream identification", "[metadata][stream]") {
  Decoder d;
  BitWriter w = message(10);
  w.u(0, 3).pc(33, 8).pc(300, 8).pc(0, 8);
  auto s = decodeOk<StreamId>(d, w.bytes());
  CHECK(s.version == 1);
  CHECK(s.provider == 33);
  CHECK(s.stream == 300);
}

TEST_CASE("stream identification extension blocks are skipped",
          "[metadata][stream]") {
  BitWriter w = message(10);
  w.u(0, 3).pc(34, 8).pc(1, 8);
  w.pc(1, 8).pc(2, 8).u(0xBEEF, 16);
  w.pc(5, 8).pc(0, 8);
  w.pc(0, 8);
  Decoder d;
  CHECK(decodeOk<StreamId>(d, w.bytes()).provider == 34);
}
