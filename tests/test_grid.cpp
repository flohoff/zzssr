/// Grid definitions: triangle chain reconstruction, heights, predictor indices.

#include "support.hpp"

using namespace ssrz;
using namespace testing;
using Catch::Approx;

namespace {

/// Grid coordinate resolution used below: n = 1, m = 4, so 1e-6 rad.
constexpr double kStep = 1e-6;
constexpr double kLat = 0.9, kLon = 0.15;

/// Description of one chain to encode. Offsets are in resolution steps.
struct ChainSpec {
  int dLat = 0, dLon = 0;                 // second point relative to the first
  std::vector<std::pair<int, int>> shape; // (ds, ss) of points 2..
  std::vector<int> useBaseline, position, addLeft, addRight;
  std::vector<int> heights; // absolute first, then differences
  int heightStep = 1;
  std::vector<std::array<int, 3>> predictorBack; // distances - 1
};

void encodeChain(BitWriter &w, const ChainSpec &c) {
  int count = c.dLat || c.dLon ? 2 + static_cast<int>(c.shape.size()) : 1;
  w.pc(count - 1, 5);
  w.pc(20, 4).rice(std::lround(kLat / kStep), 20);
  w.rice(std::lround(kLon / kStep), 20);
  w.pc(10, 4);
  if (count > 1)
    w.rice(c.dLat, 10).rice(c.dLon, 10);
  for (auto [ds, ss] : c.shape)
    w.rice(ds, 10).rice(ss, 10);
  w.flags(c.useBaseline).flags(c.position);
  w.flags(c.addLeft).flags(c.addRight);
  w.flag(!c.heights.empty());
  if (!c.heights.empty()) {
    w.pc(c.heightStep, 5).pc(6, 4).rice(c.heights[0], 6);
    if (count > 1) {
      w.pc(3, 4);
      for (size_t i = 1; i < c.heights.size(); ++i)
        w.rice(c.heights[i], 3);
    }
  }
  w.flag(!c.predictorBack.empty());
  for (const auto &abc : c.predictorBack)
    for (int back : abc)
      w.pc(back, 2);
}

Bytes grid(const std::vector<ChainSpec> &chains, int id = 1, int iod = 0) {
  BitWriter w = message(13);
  w.pc(3, 8).pc(1, 4).pc(id - 1, 4).u(iod, 3);
  w.pc(4, 2).u(1, 8).pc(chains.size() - 1, 4);
  for (const auto &c : chains)
    encodeChain(w, c);
  return w.bytes();
}

std::vector<GridPoint> points(const ChainSpec &c) {
  Decoder d;
  auto u = decodeOk<GridUpdate>(d, grid({c}));
  REQUIRE(u.ids == std::vector<int>{1});
  return d.grid(1)->chains.at(0).points;
}

/// Compare a point given as offset from the origin in resolution steps.
void checkAt(const GridPoint &p, double north, double east) {
  CHECK(p.lat == Approx(kLat + north * kStep).margin(1e-10));
  CHECK(p.lon == Approx(kLon + east * kStep).margin(1e-10));
}

/// Height of an equilateral triangle with side 1.
const double kH = std::sqrt(3.0) / 2;

} // namespace

TEST_CASE("single point and two point chains", "[grid]") {
  auto one = points({});
  REQUIRE(one.size() == 1);
  checkAt(one[0], 0, 0);
  ChainSpec c;
  c.dLat = -250;
  c.dLon = 400;
  auto two = points(c);
  REQUIRE(two.size() == 2);
  checkAt(two[1], -250, 400);
}

TEST_CASE("equilateral triangle left and right of the baseline", "[grid]") {
  // baseline pointing north; left is west
  ChainSpec c;
  c.dLat = 1000;
  c.shape = {{0, 0}};
  c.useBaseline = {1};
  c.addLeft = c.addRight = {0};
  c.position = {1};
  checkAt(points(c)[2], 500, -1000 * kH);
  c.position = {0};
  checkAt(points(c)[2], 500, 1000 * kH);
}

TEST_CASE("ds and ss deform the triangle", "[grid]") {
  // sides 300 (baseline), 400 and 500 form a right angle at the first point:
  // ds = 500 - 400 = 100, ss = 450 - 300 = 150
  ChainSpec c;
  c.dLat = 300;
  c.shape = {{100, 150}};
  c.useBaseline = {1};
  c.addLeft = c.addRight = {0};
  c.position = {1};
  checkAt(points(c)[2], 0, -400);
  c.position = {0};
  checkAt(points(c)[2], 0, 400);
}

TEST_CASE("baseline direction does not need to be north", "[grid]") {
  ChainSpec c;
  c.dLon = 300; // pointing east, so left is north
  c.shape = {{100, 150}};
  c.useBaseline = {1};
  c.addLeft = c.addRight = {0};
  c.position = {1};
  checkAt(points(c)[2], 400, 0);
}

TEST_CASE("new baselines are queued left first", "[grid]") {
  // A strip of equilateral triangles:
  //   p0 = (0, 0), p1 = (1, 0), p2 west of the baseline
  //   p3 beyond the left edge p0-p2, p4 beyond the right edge p2-p1
  ChainSpec c;
  c.dLat = 1000;
  c.shape = {{0, 0}, {0, 0}, {0, 0}};
  c.useBaseline = {1, 0, 0};
  c.position = {1, 1, 1};
  c.addLeft = {1, 0, 0};
  c.addRight = {1, 0, 0};
  auto p = points(c);
  REQUIRE(p.size() == 5);
  checkAt(p[2], 500, -1000 * kH);
  checkAt(p[3], -500, -1000 * kH);
  checkAt(p[4], 1500, -1000 * kH);
}

TEST_CASE("edges of a right hand triangle", "[grid]") {
  // p2 is east of the baseline; its left edge starts at p1, the right at p0
  ChainSpec c;
  c.dLat = 1000;
  c.shape = {{0, 0}, {0, 0}, {0, 0}};
  c.useBaseline = {1, 0, 0};
  c.position = {0, 1, 1};
  c.addLeft = {1, 0, 0};
  c.addRight = {1, 0, 0};
  auto p = points(c);
  checkAt(p[2], 500, 1000 * kH);
  checkAt(p[3], 1500, 1000 * kH); // beyond p1-p2
  checkAt(p[4], -500, 1000 * kH); // beyond p2-p0
}

TEST_CASE("the current baseline can be used again", "[grid]") {
  ChainSpec c;
  c.dLat = 300;
  c.shape = {{100, 150}, {100, 150}};
  c.useBaseline = {1, 1};
  c.position = {1, 0};
  c.addLeft = c.addRight = {0, 0};
  auto p = points(c);
  checkAt(p[2], 0, -400);
  checkAt(p[3], 0, 400);
}

TEST_CASE("missing baseline is an error", "[grid]") {
  ChainSpec c;
  c.dLat = 300;
  c.shape = {{0, 0}, {0, 0}};
  c.useBaseline = {1, 0}; // nothing was queued
  c.position = {1, 1};
  c.addLeft = c.addRight = {0, 0};
  Decoder d;
  Result r = d.decode(grid({c}));
  CHECK(r.status == Result::ERROR);
  CHECK(r.error == "grid chain has no further baseline");
  CHECK(d.grid(1) == nullptr);
}

TEST_CASE("degenerate triangles are errors", "[grid]") {
  ChainSpec c;
  c.dLat = 300;
  c.shape = {{0, -300}}; // zero length sides
  c.useBaseline = {1};
  c.position = {1};
  c.addLeft = c.addRight = {0};
  Decoder d;
  CHECK(d.decode(grid({c})).error == "degenerate grid triangle");
}

TEST_CASE("heights are accumulated along the chain", "[grid]") {
  ChainSpec c;
  c.dLat = 300;
  c.shape = {{100, 150}};
  c.useBaseline = {1};
  c.position = {1};
  c.addLeft = c.addRight = {0};
  c.heights = {87, 34, -21};
  c.heightStep = 2;
  Decoder d;
  decodeOk<GridUpdate>(d, grid({c}));
  const Grid &g = *d.grid(1);
  CHECK(g.hasHeight);
  CHECK(g.chains[0].points[0].height == 174);
  CHECK(g.chains[0].points[1].height == 242);
  CHECK(g.chains[0].points[2].height == 200);
}

TEST_CASE("height of a single point chain", "[grid]") {
  ChainSpec c;
  c.heights = {-12};
  Decoder d;
  decodeOk<GridUpdate>(d, grid({c}));
  CHECK(d.grid(1)->chains[0].points[0].height == -12);
}

TEST_CASE("predictor indices are backward distances", "[grid]") {
  ChainSpec c;
  c.dLat = 300;
  c.shape = {{0, 0}, {0, 0}, {0, 0}};
  c.useBaseline = {1, 1, 1};
  c.position = {1, 0, 1};
  c.addLeft = c.addRight = {0, 0, 0};
  c.predictorBack = {{0, 1, 2}, {3, 0, 1}}; // for points 3 and 4
  Decoder d;
  decodeOk<GridUpdate>(d, grid({c}));
  const auto &p = d.grid(1)->chains[0].predictors;
  REQUIRE(p.size() == 2);
  CHECK(p[0] == std::array<int, 3>{2, 1, 0});
  CHECK(p[1] == std::array<int, 3>{0, 3, 2});
}

TEST_CASE("predictor index before the chain start is an error", "[grid]") {
  ChainSpec c;
  c.dLat = 300;
  c.shape = {{0, 0}, {0, 0}};
  c.useBaseline = {1, 1};
  c.position = {1, 0};
  c.addLeft = c.addRight = {0, 0};
  c.predictorBack = {{3, 0, 0}}; // point 3 - 4 < 0
  Decoder d;
  CHECK(d.decode(grid({c})).error == "bad grid predictor index");
}

TEST_CASE("several chains and grid identity", "[grid]") {
  ChainSpec two;
  two.dLat = 100;
  Decoder d;
  decodeOk<GridUpdate>(d, grid({two, {}, two}, 14, 5));
  const Grid *g = d.grid(14);
  REQUIRE(g);
  CHECK(g->iod == 5);
  CHECK(g->chains.size() == 3);
  CHECK(g->numPoints() == 5);
  CHECK_FALSE(g->hasHeight);
  CHECK(d.grid(1) == nullptr);
}

TEST_CASE("one message may define several grids", "[grid]") {
  Decoder d;
  auto u = decodeOk<GridUpdate>(d, zm013({{1, 0}, {2, 3}, {40, 7}}));
  CHECK(u.ids == std::vector<int>{1, 2, 40});
  CHECK(d.grid(2)->iod == 3);
  checkAt(d.grid(40)->chains[0].points[0],
          std::lround((9000e-4 - kLat) / kStep),
          std::lround((1700e-4 - kLon) / kStep));
}

TEST_CASE("a newer definition replaces a grid", "[grid]") {
  Decoder d;
  decodeOk<GridUpdate>(d, zm013({{1, 0}}));
  decodeOk<GridUpdate>(d, zm013({{1, 1}}));
  CHECK(d.grid(1)->iod == 1);
}

TEST_CASE("unsupported grid tag", "[grid]") {
  BitWriter w = message(13);
  w.pc(4, 8);
  Decoder d;
  CHECK(d.decode(w.bytes()).error == "unsupported ZM013 tag");
}
