/// Damaged, truncated and hostile input. The decoder reads data received over
/// the air, so it must never crash, hang or silently accept inconsistent data.
/// Run with -DSANITIZE=ON to let ASan and UBSan watch these tests.

#include "support.hpp"

#include <random>

using namespace ssrz;
using namespace testing;

namespace {

/// One valid message of every supported type, in an order in which all of them
/// decode.
std::vector<Bytes> session() {
  std::vector<Bytes> s;
  s.push_back(zm011(standardGroups(), standardGroups()));
  s.push_back(zm012(0, standardMeta()));
  s.push_back(zm013({{1, 0}}));
  s.push_back(LowRateMessage{}.bytes());
  BitWriter hr = message(1);
  hr.u(1, 10).flag(true).block({1, 2, 3, 4, 5});
  s.push_back(hr.bytes());
  BitWriter gi = message(3);
  gi.u(1, 10).pc(0, 4).u(0, 3).flag(true);
  for (int i = 0; i < 5; ++i)
    gi.flag(false).block({i, -i});
  s.push_back(gi.bytes());
  BitWriter gt = message(4);
  gt.u(1, 10).pc(0, 4).u(0, 3).flag(false).block({1, 2});
  s.push_back(gt.bytes());
  BitWriter ri = message(5);
  ri.u(1, 10).flag(true).block({1, 2, 3, 4, 5});
  ri.block({1, 2, 3, 4, 5, 6, 7, 8, 9, 10});
  s.push_back(ri.bytes());
  BitWriter vt = message(6);
  vt.u(1, 10).flag(true).pc(0, 3, 1).rice(12345, 10, true);
  s.push_back(vt.bytes());
  BitWriter rt = message(7);
  rt.u(1, 10).pc(0, 8).block({1}).block({1, 2}).flag(false);
  s.push_back(rt.bytes());
  BitWriter tt = message(9);
  tt.pc(6, 2, 1).u(1, 12).u(2, 20);
  s.push_back(tt.bytes());
  BitWriter id = message(10);
  id.u(0, 3).pc(33, 8).pc(0, 8).pc(0, 8);
  s.push_back(id.bytes());
  BitWriter ls = message(24);
  ls.pc(1, 8).pc(1, 5).u(5, 4).sint(0, 4).u(0, 2);
  s.push_back(ls.bytes());
  return s;
}

/// Decoder state after the whole session.
Decoder primed() {
  Decoder d;
  for (const Bytes &m : session()) {
    Result r = d.decode(m);
    INFO("message " << r.number << ": " << r.error);
    REQUIRE(r.status == Result::OK);
  }
  return d;
}

} // namespace

TEST_CASE("the reference session decodes", "[robustness]") { primed(); }

TEST_CASE("truncation at every length is rejected", "[robustness]") {
  Decoder d = primed();
  for (const Bytes &m : session()) {
    for (size_t length = 0; length < m.size(); ++length) {
      Bytes cut(m.begin(), m.begin() + length);
      Decoder copy = d;
      Result r = copy.decode(cut);
      INFO("message " << d.decode(m).number << " cut to " << length);
      CHECK(r.status != Result::OK);
    }
  }
}

TEST_CASE("trailing bytes are rejected", "[robustness]") {
  Decoder d = primed();
  for (Bytes m : session()) {
    m.push_back(0);
    Result r = d.decode(m);
    INFO("message " << r.number);
    CHECK(r.status == Result::ERROR);
    CHECK(r.error == "unread data at end of message");
  }
}

TEST_CASE("non zero padding is rejected", "[robustness]") {
  Decoder d;
  BitWriter w = message(9);
  w.pc(6, 2, 1).u(1, 12).u(2, 20);
  REQUIRE(w.size() % 8 != 0);
  Bytes m = w.bytes();
  m.back() |= 1;
  CHECK(d.decode(m).error == "non-zero padding");
}

TEST_CASE("payloads that are not SSRZ", "[robustness]") {
  Decoder d;
  CHECK(d.decode({}).status == Result::ERROR);
  CHECK(d.decode({0x3F, 0xB0, 0, 0}).status == Result::ERROR);
  Result r = d.decode(message(8).u(0, 8).bytes());
  CHECK(r.number == 8);
  CHECK(r.error == "unsupported message type");
  CHECK(d.decode(message(25).u(0, 8).bytes()).status == Result::ERROR);
}

TEST_CASE("a rejected message leaves the state untouched", "[robustness]") {
  Decoder d;
  decodeOk<GroupsUpdate>(d, zm011(standardGroups(), standardGroups()));

  // new groups followed by garbage
  Bytes groups = zm011({{{GPS, {9}}}}, {});
  groups.push_back(0xFF);
  CHECK(d.decode(groups).status == Result::ERROR);
  CHECK(d.groups()->lowRate.size() == 1);
  CHECK(d.groups()->lowRate[0].size() == 5);

  Bytes grid = zm013({{1, 0}});
  grid.push_back(0);
  CHECK(d.decode(grid).status == Result::ERROR);
  CHECK(d.grid(1) == nullptr);

  Bytes meta = zm012(0, standardMeta());
  meta.resize(meta.size() / 2);
  CHECK(d.decode(meta).status == Result::ERROR);
  CHECK(d.metadata().iod == -1);
  CHECK_FALSE(d.metadata().highRate);
}

TEST_CASE("a corrupt low rate message keeps the satellite list",
          "[robustness]") {
  Decoder d = primed();
  LowRateMessage fewer;
  fewer.present = {1, 0, 0, 0, 0};
  Bytes m = fewer.bytes();
  m.push_back(0);
  CHECK(d.decode(m).status == Result::ERROR);
  // the high rate message for five satellites still fits
  CHECK(d.decode(session()[4]).status == Result::OK);
}

TEST_CASE("random bit errors never break the decoder", "[robustness][fuzz]") {
  const Decoder base = primed();
  const auto messages = session();
  std::mt19937 rng(12345);
  for (int round = 0; round < 40000; ++round) {
    Bytes m = messages[rng() % messages.size()];
    for (int flips = 1 + rng() % 8; flips; --flips) {
      // spare the header, so that the body parsers get exercised
      size_t bit = 25 + rng() % (m.size() * 8 - 25);
      m[bit / 8] ^= 1 << (bit % 8);
    }
    if (rng() % 8 == 0)
      m.resize(rng() % (m.size() + 8));
    Decoder d = base;
    Result r = d.decode(m);
    if (r.status != Result::OK)
      REQUIRE(std::holds_alternative<std::monostate>(r.message));
    // the damaged state must still be usable
    d.decode(messages[3]);
    d.decode(messages[5]);
  }
}

TEST_CASE("random payloads never break the decoder", "[robustness][fuzz]") {
  const Decoder base = primed();
  std::mt19937 rng(99);
  for (int round = 0; round < 40000; ++round) {
    BitWriter w = message(1 + rng() % 30);
    for (int n = rng() % 200; n; --n)
      // biased to ones, which drives prefix codes to large values
      w.u(rng() % 3 ? rng() | rng() : rng(), 8);
    Decoder d = base;
    Result r = d.decode(w.bytes());
    REQUIRE((r.status == Result::OK) == r.error.empty());
  }
}

TEST_CASE("random frames survive the whole chain", "[robustness][fuzz]") {
  std::mt19937 rng(7);
  FrameParser parser;
  Decoder d = primed();
  const auto messages = session();
  size_t good = 0;
  for (int round = 0; round < 3000; ++round) {
    Bytes f = frame(messages[rng() % messages.size()]);
    if (rng() % 4 == 0)
      f[rng() % f.size()] ^= 1 << rng() % 8;
    parser.feed(f.data(), f.size());
    Bytes payload;
    while (parser.next(payload))
      good += d.decode(payload).status == Result::OK;
  }
  CHECK(good > 1500);
}
