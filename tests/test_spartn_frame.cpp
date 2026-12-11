/// SPARTN transport layer: checksums, framing.

#include "spartn/bit_writer.hpp"
#include "spartn/crc.hpp"
#include "spartn/frame.hpp"

#include <catch2/catch_test_macros.hpp>

namespace {

/// Two frames of a commercial service (encrypted, 32 bit time tag), as they
/// appear in the test data of u-blox's open source utilities (Apache 2). They
/// prove the two checksums on data that was not made by this code.
const std::vector<uint8_t> kFrame0 = {
    0x73, 0x00, 0x16, 0x69, 0x08, 0xBF, 0x33, 0xD0, 0x78, 0x6C, 0x2D, 0x48,
    0x2A, 0x18, 0xF0, 0xC0, 0x3E, 0x1D, 0x9C, 0x37, 0x7E, 0x9A, 0x5E, 0xE8,
    0x39, 0xC6, 0x0E, 0xBD, 0xDE, 0xA9, 0x7D, 0x43, 0xB9, 0x17, 0x96, 0xC7,
    0x04, 0xAF, 0x9A, 0x4B, 0xBF, 0x70, 0x65, 0xC3, 0x66, 0x80, 0xCA, 0x45,
    0x20, 0x16, 0x41, 0xA4, 0x14, 0x2B, 0x5B, 0xD4, 0x11, 0x6F, 0x64};
const std::vector<uint8_t> kFrame1 = {
    0x73, 0x00, 0x0E, 0xEC, 0x18, 0xBF, 0x35, 0x21, 0x68, 0x6C, 0x23,
    0x88, 0x6B, 0x42, 0x36, 0xE3, 0xEB, 0x8E, 0xBF, 0x29, 0x6E, 0x26,
    0x02, 0x93, 0x09, 0xBF, 0x14, 0xC3, 0x3A, 0xF9, 0x34, 0xE4, 0x99,
    0x6D, 0xCC, 0xAF, 0xC1, 0x24, 0xBC, 0x35, 0xC4, 0x95, 0x43, 0xBF};

void checkReal(const std::vector<uint8_t> &f) {
  uint8_t head[3] = {f[1], f[2], static_cast<uint8_t>(f[3] & 0xF0)};
  CHECK(spartn::crc4(head, 3) == (f[3] & 0x0F));
  // CRC-24 (type 2) over everything between the preamble and itself
  uint32_t sent = f[f.size() - 3] << 16 | f[f.size() - 2] << 8 | f.back();
  CHECK(spartn::crc(spartn::kCrc24, f.data() + 1, f.size() - 4) == sent);
}

} // namespace

TEST_CASE("checksums agree with frames of a real service", "[spartn]") {
  checkReal(kFrame0);
  checkReal(kFrame1);
}

TEST_CASE("checksums of the standard check string", "[spartn]") {
  const uint8_t text[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  CHECK(spartn::crc(spartn::kCrc8, text, 9) == 0xF4);    // CRC-8
  CHECK(spartn::crc(spartn::kCrc16, text, 9) == 0x31C3); // CRC-16/XMODEM
  CHECK(spartn::crc(spartn::kCrc32, text, 9) ==
        0xFC891918); // CRC-32/MPEG-2, inverted
}

TEST_CASE("bits are packed most significant first", "[spartn]") {
  spartn::BitWriter w;
  w.put(5, 3);
  w.flag(true);
  w.put(0x1234, 16);
  CHECK(w.size() == 20);
  CHECK(w.bytes() == std::vector<uint8_t>{0xB1, 0x23, 0x40});
}

TEST_CASE("a frame is written and read again", "[spartn]") {
  std::vector<uint8_t> payload = {1, 2, 3, 4, 5, 6, 7};
  gnss::GpsTime t = gnss::GpsTime::fromWeekTow(2400, 123456);
  for (int crcType = 0; crcType < 4; ++crcType) {
    std::vector<uint8_t> f =
        spartn::encodeFrame(2, 0, t, 33, 5, payload, crcType);
    CHECK(f[0] == 0x73);
    spartn::Frame d;
    REQUIRE(spartn::decodeFrame(f.data(), f.size(), d) == f.size());
    CHECK(d.type == 2);
    CHECK(d.subtype == 0);
    CHECK(d.solutionId == 33);
    CHECK(d.processorId == 5);
    CHECK(d.crcType == crcType);
    CHECK(d.payload == payload);
    CHECK(spartn::kTimeTagOrigin + d.timeTag == t.sec);
    // any damage is noticed
    for (size_t i = 1; i < f.size(); ++i) {
      std::vector<uint8_t> bad = f;
      bad[i] ^= 0x10;
      CHECK(spartn::decodeFrame(bad.data(), bad.size(), d) == 0);
    }
    CHECK(spartn::decodeFrame(f.data(), f.size() - 1, d) == 0);
  }
}

TEST_CASE("the time tag starts in 2010", "[spartn]") {
  // week 1564 begins on 2009-12-27, five days before the origin
  gnss::GpsTime t = gnss::GpsTime::fromWeekTow(1564, 5 * 86400);
  CHECK(t.sec == spartn::kTimeTagOrigin);
}
