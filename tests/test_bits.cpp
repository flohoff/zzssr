/// Bit reader and prefix codes.

#include "ssrz/bits.hpp"
#include "support.hpp"

using ssrz::BitReader;
using testing::BitWriter;

namespace {
/// Decode a bit string as PC(n, db, nmax) and require full consumption.
uint64_t pc(const std::string &s, unsigned n, unsigned db, unsigned nmax = 0) {
  BitWriter w;
  w.raw(s);
  size_t bits = w.size();
  auto v = w.bytes();
  BitReader r(v.data(), v.size());
  uint64_t x = r.prefix(n, db, nmax);
  CHECK(r.ok());
  CHECK(r.pos() == bits);
  return x;
}
} // namespace

TEST_CASE("reads unsigned fields across byte boundaries", "[bits]") {
  const uint8_t data[] = {0xAB, 0xCD, 0xEF, 0x01};
  BitReader r(data, sizeof data);
  CHECK(r.u(4) == 0xA);
  CHECK(r.u(8) == 0xBC);
  CHECK(r.u(1) == 1);
  CHECK(r.pos() == 13);
  CHECK(r.left() == 19);
  CHECK(r.u(19) == 0x5EF01);
  CHECK(r.left() == 0);
  CHECK(r.ok());
}

TEST_CASE("reads 64 bit and zero width fields", "[bits]") {
  const uint8_t data[] = {1, 2, 3, 4, 5, 6, 7, 8};
  BitReader r(data, sizeof data);
  CHECK(r.u(0) == 0);
  CHECK(r.u(64) == 0x0102030405060708ULL);
  CHECK(r.u(0) == 0);
  CHECK(r.ok());
}

TEST_CASE("overrun returns zero and is sticky", "[bits]") {
  const uint8_t data[] = {0xFF};
  BitReader r(data, 1);
  CHECK(r.u(7) == 0x7F);
  CHECK(r.u(2) == 0);
  CHECK_FALSE(r.ok());
  CHECK(r.left() == 0);
  // even a read that would have fitted fails now
  CHECK(r.u(1) == 0);
  CHECK_FALSE(r.ok());
}

TEST_CASE("rejects fields wider than 64 bits", "[bits]") {
  const uint8_t data[16] = {};
  BitReader r(data, sizeof data);
  r.u(65);
  CHECK_FALSE(r.ok());
}

TEST_CASE("empty buffer", "[bits]") {
  BitReader r(nullptr, 0);
  CHECK(r.left() == 0);
  CHECK(r.u(0) == 0);
  CHECK(r.ok());
  CHECK(r.u(1) == 0);
  CHECK_FALSE(r.ok());
}

TEST_CASE("PC(1,0) is a unary code", "[bits][prefix]") {
  CHECK(pc("0", 1, 0) == 0);
  CHECK(pc("10", 1, 0) == 1);
  CHECK(pc("11110", 1, 0) == 4);
  CHECK(pc("11111111111110", 1, 0) == 13);
}

TEST_CASE("PC(2,0) extends in two bit blocks", "[bits][prefix]") {
  CHECK(pc("00", 2, 0) == 0);
  CHECK(pc("10", 2, 0) == 2);
  CHECK(pc("11 00", 2, 0) == 3);
  CHECK(pc("11 10", 2, 0) == 5);
  CHECK(pc("11 11 00", 2, 0) == 6);
  CHECK(pc("11 11 11 01", 2, 0) == 10);
}

TEST_CASE("PC(2,1,5) blocks grow up to five bits", "[bits][prefix]") {
  CHECK(pc("10", 2, 1, 5) == 2);
  CHECK(pc("11 000", 2, 1, 5) == 3);
  CHECK(pc("11 110", 2, 1, 5) == 9);
  CHECK(pc("11 111 0000", 2, 1, 5) == 10);
  CHECK(pc("11 111 1110", 2, 1, 5) == 24);
  CHECK(pc("11 111 1111 00000", 2, 1, 5) == 25);
  CHECK(pc("11 111 1111 11111 00000", 2, 1, 5) == 56);
}

TEST_CASE("PC(8,0)", "[bits][prefix]") {
  CHECK(pc("00000111", 8, 0) == 7);
  CHECK(pc("11111110", 8, 0) == 254);
  CHECK(pc("11111111 00000000", 8, 0) == 255);
  CHECK(pc("11111111 00000011", 8, 0) == 258);
}

TEST_CASE("truncated prefix codes fail and terminate", "[bits][prefix]") {
  for (unsigned n : {1u, 2u, 8u}) {
    std::vector<uint8_t> ones(32, 0xFF);
    BitReader r(ones.data(), ones.size());
    CHECK(r.prefix(n, 0) == 0);
    CHECK_FALSE(r.ok());
  }
  // growing blocks without limit must not run away either
  std::vector<uint8_t> ones(1024, 0xFF);
  BitReader r(ones.data(), ones.size());
  r.prefix(2, 1);
  CHECK_FALSE(r.ok());
}

TEST_CASE("the test encoder and the reader agree", "[bits][prefix]") {
  struct Code {
    unsigned n, db, nmax;
  };
  for (Code c : {Code{1, 0, 0}, Code{2, 0, 0}, Code{2, 1, 5}, Code{3, 1, 0},
                 Code{4, 0, 0}, Code{10, 0, 0}}) {
    for (uint64_t value = 0; value < 300; ++value) {
      BitWriter w;
      w.pc(value, c.n, c.db, c.nmax);
      auto bytes = w.bytes();
      BitReader r(bytes.data(), bytes.size());
      REQUIRE(r.prefix(c.n, c.db, c.nmax) == value);
      REQUIRE(r.pos() == w.size());
    }
  }
}
