/// RTCM3 framing, message type detection, satellite and signal names.

#include "ssrz/signals.hpp"
#include "support.hpp"

#include <random>

using namespace ssrz;
using testing::Bytes;
using testing::frame;

namespace {
/// Feed `input` in pieces of `step` bytes and collect all payloads.
std::vector<Bytes> parse(FrameParser &p, const Bytes &input,
                         size_t step = SIZE_MAX) {
  std::vector<Bytes> out;
  Bytes payload;
  for (size_t i = 0; i < input.size();) {
    size_t n = std::min(step, input.size() - i);
    p.feed(input.data() + i, n);
    i += n;
    while (p.next(payload))
      out.push_back(payload);
  }
  while (p.next(payload, true))
    out.push_back(payload);
  return out;
}

std::vector<Bytes> parse(const Bytes &input, size_t step = SIZE_MAX) {
  FrameParser p;
  return parse(p, input, step);
}

Bytes concat(std::initializer_list<Bytes> parts) {
  Bytes all;
  for (const auto &p : parts)
    all.insert(all.end(), p.begin(), p.end());
  return all;
}
} // namespace

TEST_CASE("CRC-24Q known values", "[frame][crc]") {
  const char *check = "123456789";
  CHECK(crc24q(reinterpret_cast<const uint8_t *>(check), 9) == 0xCDE703);
  CHECK(crc24q(nullptr, 0) == 0);
  const uint8_t one = 1;
  CHECK(crc24q(&one, 1) == 0x864CFB);
}

TEST_CASE("appending the CRC gives a zero remainder", "[frame][crc]") {
  Bytes f = frame({1, 2, 3, 4, 5});
  CHECK(crc24q(f.data(), f.size()) == 0);
}

TEST_CASE("extracts consecutive frames", "[frame]") {
  Bytes a{1, 2, 3}, b{4}, c(200, 0x55);
  auto out = parse(concat({frame(a), frame(b), frame(c)}));
  REQUIRE(out.size() == 3);
  CHECK(out[0] == a);
  CHECK(out[1] == b);
  CHECK(out[2] == c);
}

TEST_CASE("empty and maximum length payloads", "[frame]") {
  Bytes empty, largest(1023, 0xD3);
  auto out = parse(concat({frame(empty), frame(largest)}));
  REQUIRE(out.size() == 2);
  CHECK(out[0].empty());
  CHECK(out[1] == largest);
}

TEST_CASE("input may arrive in any chunk size", "[frame]") {
  Bytes a(100, 7), b(300, 0xD3);
  Bytes stream = concat({{9, 9}, frame(a), {0xD3}, frame(b)});
  for (size_t step : {1, 2, 3, 5, 64, 107, 1000}) {
    auto out = parse(stream, step);
    INFO("step " << step);
    REQUIRE(out.size() == 2);
    CHECK(out[0] == a);
    CHECK(out[1] == b);
  }
}

TEST_CASE("skips garbage and counts it", "[frame]") {
  FrameParser p;
  Bytes good = frame({42});
  auto out = parse(p, concat({{1, 2, 3, 4}, good, {5, 6}}));
  CHECK(out.size() == 1);
  CHECK(p.skipped() == 6);
  CHECK(p.badCrc() == 0);
}

TEST_CASE("rejects a corrupted frame", "[frame]") {
  Bytes payload{10, 20, 30, 40};
  Bytes good = frame(payload);
  // every single bit error must be detected
  for (size_t byte = 0; byte < good.size(); ++byte) {
    for (int bit = 0; bit < 8; ++bit) {
      Bytes bad = good;
      bad[byte] ^= 1 << bit;
      INFO("byte " << byte << " bit " << bit);
      CHECK(parse(bad).empty());
    }
  }
}

TEST_CASE("recovers the frame after a corrupted one", "[frame]") {
  Bytes bad = frame({1, 1, 1});
  bad.back() ^= 0x80;
  FrameParser p;
  auto out = parse(p, concat({bad, frame({2, 2})}));
  REQUIRE(out.size() == 1);
  CHECK(out[0] == Bytes{2, 2});
  CHECK(p.badCrc() == 1);
  CHECK(p.skipped() == bad.size());
}

TEST_CASE("finds a frame hidden behind a false preamble", "[frame]") {
  // claims 1023 bytes, which would swallow the real frame
  FrameParser p;
  Bytes real = frame({3, 4, 5});
  auto out = parse(p, concat({{0xD3, 0x03, 0xFF}, real}));
  REQUIRE(out.size() == 1);
  CHECK(out[0] == Bytes{3, 4, 5});
}

TEST_CASE("waits for more data unless at the end", "[frame]") {
  Bytes f = frame({1, 2, 3, 4, 5, 6});
  FrameParser p;
  Bytes payload;
  p.feed(f.data(), f.size() - 1);
  CHECK_FALSE(p.next(payload));
  CHECK(p.skipped() == 0);
  p.feed(&f.back(), 1);
  CHECK(p.next(payload));
}

TEST_CASE("a truncated frame at the end is dropped", "[frame]") {
  Bytes f = frame({1, 2, 3, 4, 5, 6});
  for (size_t length = 0; length < f.size(); ++length) {
    Bytes cut(f.begin(), f.begin() + length);
    CHECK(parse(cut).empty());
  }
}

TEST_CASE("non zero reserved bits are no frame", "[frame]") {
  Bytes f = frame({1});
  f[1] |= 0x04;
  uint32_t c = crc24q(f.data(), f.size() - 3); // even with a matching CRC
  f[f.size() - 3] = c >> 16;
  f[f.size() - 2] = c >> 8;
  f[f.size() - 1] = c;
  CHECK(parse(f).empty());
}

TEST_CASE("random noise between frames loses nothing", "[frame]") {
  std::mt19937 rng(1);
  Bytes stream;
  std::vector<Bytes> sent;
  for (int i = 0; i < 200; ++i) {
    for (int n = rng() % 20; n; --n)
      stream.push_back(rng() % 4 ? rng() : 0xD3);
    Bytes payload(rng() % 100);
    for (auto &b : payload)
      b = rng();
    sent.push_back(payload);
    Bytes f = frame(payload);
    stream.insert(stream.end(), f.begin(), f.end());
  }
  CHECK(parse(stream, 97) == sent);
}

TEST_CASE("message number of SSRZ payloads", "[frame]") {
  for (int number : {1, 2, 3, 4, 7, 9, 10, 11, 12, 13, 24, 25, 60})
    CHECK(messageNumber(testing::message(number).bytes()) == number);
}

TEST_CASE("indicators as seen on air", "[frame]") {
  testing::BitWriter w;
  w.u(4090, 12).u(7, 4).raw("11 111 1101");
  CHECK(messageNumber(w.bytes()) == 24);
}

TEST_CASE("other payloads have no message number", "[frame]") {
  testing::BitWriter type, subtype;
  type.u(1019, 12).u(7, 4).u(0, 16);
  subtype.u(4090, 12).u(6, 4).u(0, 16);
  CHECK(messageNumber(type.bytes()) == 0);
  CHECK(messageNumber(subtype.bytes()) == 0);
  CHECK(messageNumber({}) == 0);
  CHECK(messageNumber({0xFF, 0xA7}) == 0); // indicator missing
}

TEST_CASE("satellite names", "[signals]") {
  CHECK(satName({GPS, 5}) == "G05");
  CHECK(satName({GLO, 24}) == "R24");
  CHECK(satName({GAL, 36}) == "E36");
  CHECK(satName({QZS, 1}) == "J01");
  CHECK(satName({SBS, 20}) == "S20");
  CHECK(satName({BDS, 63}) == "C63");
  CHECK(satName({IRN, 2}) == "I02");
  CHECK(satName({12, 1}) == "?01");
}

TEST_CASE("signal names follow the SSRZ bit tables", "[signals]") {
  CHECK(signalName(GPS, 0) == "1C");
  CHECK(signalName(GPS, 11) == "2W");
  CHECK(signalName(GPS, 15) == "5Q");
  CHECK(signalName(GPS, 19) == "1X");
  CHECK(signalName(GLO, 2) == "2P");
  CHECK(signalName(GLO, 3) == "2C");
  CHECK(signalName(GAL, 2) == "1C");
  CHECK(signalName(GAL, 6) == "5Q");
  CHECK(signalName(GAL, 9) == "7Q");
  CHECK(signalName(GAL, 12) == "8Q");
  CHECK(signalName(QZS, 12) == "1X");
  CHECK(signalName(SBS, 3) == "5X");
  CHECK(signalName(BDS, 0) == "2I");
  CHECK(signalName(BDS, 10) == "1P");
  CHECK(signalName(BDS, 22) == "8X");
}

TEST_CASE("reserved and unknown signals", "[signals]") {
  CHECK(signalName(GPS, 3) == "?3");
  CHECK(signalName(GPS, 31) == "?31");
  CHECK(signalName(IRN, 0) == "?0");
  CHECK(signalName(-1, 0) == "?0");
  CHECK(signalName(GPS, -1) == "?-1");
}
