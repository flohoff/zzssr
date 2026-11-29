/// \file
/// Satellite groups (ZM011), metadata (ZM012), grids (ZM013), leap seconds.

#include "ssrz/parser.hpp"

#include <algorithm>

namespace ssrz {

namespace {
/// Upper limits that no real service gets near; they bound allocations when the
/// data is corrupt.
constexpr int kMaxGridPoints = 1024;
constexpr int kMaxOrder = 15;
} // namespace

// ---------------------------------------------------------------------------
// Satellite groups
// ---------------------------------------------------------------------------

std::vector<SatId> Parser::satGroup() {
  unsigned systems = mask(16); // bit 0 = GPS
  // First the highest satellite ID of every listed system, then the mode, and
  // only then the optional satellite masks.
  std::array<int, kNumGnss> maxId{};
  for (int s = 0; s < kNumGnss; ++s)
    if (systems >> s & 1)
      maxId[s] = static_cast<int>(u(7));

  int mode = static_cast<int>(u(4));
  require(mode == 0 || mode == 6, "unsupported satellite group mode");

  std::vector<SatId> sats;
  for (int s = 0; s < kNumGnss; ++s) {
    if (!(systems >> s & 1))
      continue;
    // mode 0: explicit mask; mode 6: every satellite from 1 to maxId
    std::vector<bool> mask =
        mode == 0 ? bitList(maxId[s]) : std::vector<bool>(maxId[s], true);
    for (int i = 0; i < maxId[s]; ++i)
      if (mask[i])
        sats.push_back({s, i + 1});
  }
  return sats; // sorted by construction
}

void Parser::satGroups() {
  SatGroups g;
  // With metadata tag 1 these counts are the number of groups itself. (Other
  // places of the spec use "count - 1" for the same data field.)
  g.lowRate.resize(u(5));
  for (auto &group : g.lowRate)
    group = satGroup();
  g.highRate.resize(u(5));
  for (auto &group : g.highRate)
    group = satGroup();
  d_.groups_ = std::move(g);
}

// ---------------------------------------------------------------------------
// Common building blocks
// ---------------------------------------------------------------------------

Timing Parser::timing() {
  Timing t;
  t.interval = static_cast<int>(u(6));
  t.offset = static_cast<int>(u(6));
  return t;
}

std::vector<Timing> Parser::satTimings(size_t groups) {
  require(groups <= 32, "too many satellite groups");
  std::vector<Timing> list(u(5) + 1);
  for (auto &t : list) {
    t = timing();
    auto mask = bitList(groups);
    for (size_t i = 0; i < groups; ++i)
      t.groups |= static_cast<uint32_t>(mask[i]) << i;
  }
  return list;
}

SatParam Parser::satParam(const std::vector<double> &resolution) {
  SatParam param;
  param.resolution = resolution;
  param.blocks.resize(pc(2, 1, 5, 64)); // number of Rice blocks
  for (auto &block : param.blocks) {
    block.systems = static_cast<uint16_t>(mask(16));
    // one default bin size per component
    for (size_t c = 0; c < resolution.size(); ++c)
      block.p0.push_back(pc(2, 1, 5, 40));
  }
  return param;
}

SignalMask Parser::signalMask() {
  SignalMask signals{};
  unsigned systems = mask(16);
  for (int s = 0; s < kNumGnss; ++s)
    if (systems >> s & 1)
      signals[s] = mask(32); // bit 0 = first signal of the table
  return signals;
}

ModelParams Parser::modelParams() {
  ModelParams m;
  m.id = static_cast<int>(u(8));
  m.version = static_cast<int>(u(8));
  m.ints.resize(u(8));
  for (auto &v : m.ints)
    v = static_cast<int32_t>(u(32));
  m.floats.resize(u(8));
  for (auto &v : m.floats)
    v = f32();
  return m;
}

std::vector<MaskRiceDef> Parser::maskRiceDefs(size_t maskBits, bool maskFirst) {
  std::vector<MaskRiceDef> defs(pc(2, 1, 5, 64));
  for (auto &def : defs) {
    // The two definition blocks of the spec differ in field order only:
    // coefficient blocks (ZDB024) and parameter blocks (ZDB028) both send the
    // mask before the bin size; `maskFirst` keeps that explicit at call sites.
    if (maskFirst)
      def.mask = bitList(maskBits);
    def.p0 = pc(2, 1, 5, 40);
    if (!maskFirst)
      def.mask = bitList(maskBits);
  }
  return defs;
}

// ---------------------------------------------------------------------------
// ZM012: a list of metadata blocks
// ---------------------------------------------------------------------------

void Parser::metadataMessage() {
  int iod = static_cast<int>(u(2));
  // A new IOD invalidates every block received before, and the satellite list
  // that was built with it.
  if (iod != d_.meta_.iod) {
    d_.meta_ = Metadata{};
    d_.meta_.iod = iod;
    d_.lowRate_.clear();
  }

  // Each block is: tag (layout version), type (which block), size in bits,
  // content. Tag 0 ends the list.
  while (int tag = pc(8)) {
    int type = pc(8);
    size_t size = u(13);
    require(size <= r_.left(), "metadata block too long");
    size_t end = r_.pos() + size;

    // The tags are the ones used by the SAPOS and demonstrator streams.
    auto expect = [&](int supported) {
      require(tag == supported, "unsupported metadata block tag");
    };
    switch (type) {
    case 1:
      expect(1);
      d_.meta_.highRate = highRateMeta();
      break;
    case 2:
      expect(1);
      d_.meta_.lowRate = lowRateMeta();
      break;
    case 3:
      expect(1);
      d_.meta_.gridIono = gridIonoMeta();
      break;
    case 4:
      expect(2);
      d_.meta_.gridTropo = gridTropoMeta();
      break;
    case 5:
      expect(1);
      d_.meta_.regIono = regIonoMeta();
      break;
    case 6:
      expect(3);
      d_.meta_.vtec = vtecMeta();
      break;
    case 7:
      expect(3);
      d_.meta_.regTropo = regTropoMeta();
      break;
    case 11:
      expect(1);
      satGroups();
      break;
    case 24:
      expect(1);
      leapSecond();
      break;
    default:
      // The size field exists so that unknown blocks can be stepped over.
      while (r_.pos() < end)
        u(static_cast<unsigned>(std::min<size_t>(64, end - r_.pos())));
    }
    // every decoder must consume exactly the announced size
    if (r_.pos() != end)
      throw DecodeError{"metadata block " + std::to_string(type) +
                        " size mismatch: " + std::to_string(size) +
                        " bits announced, " +
                        std::to_string(r_.pos() + size - end) + " read"};
  }
}

HighRateMeta Parser::highRateMeta() {
  HighRateMeta m;
  u(5); // number of high rate groups, coded differently than in ZMB011
  m.timing = satTimings(groups().highRate.size());

  require(u(2) == 1, "unexpected number of high rate clock terms");
  double clock = pc(10) * 1e-4;
  m.clock = satParam({clock});

  int orbitTerms = static_cast<int>(u(2));
  require(orbitTerms <= 1, "unexpected number of high rate orbit terms");
  if (orbitTerms) {
    double orbit = pc(10) * 1e-4;
    m.orbit = satParam({orbit});
  }
  return m;
}

LowRateMeta Parser::lowRateMeta() {
  LowRateMeta m;
  u(5); // number of low rate groups, see below
  // The count here is not coded the same way as in ZMB011; the groups that are
  // already known give the mask width reliably.
  size_t groupCount = groups().lowRate.size();
  m.timing = satTimings(groupCount);

  // broadcast ephemeris IOD widths
  unsigned systems = mask(16);
  for (int s = 0; s < kNumGnss; ++s)
    if (systems >> s & 1)
      m.iodBits[s] = static_cast<int>(u(4));
  require(pc(2) == 1, "unsupported ephemeris IOD tag"); // 1 = use unmodified

  // clock: C0 in 0.1 mm, C1 in 0.01 mm/s
  int clockTerms = static_cast<int>(u(2));
  require(clockTerms == 1 || clockTerms == 2, "unexpected clock terms");
  std::vector<double> clock{pc(10) * 1e-4};
  if (clockTerms == 2)
    clock.push_back(pc(10) * 1e-5);
  m.clock = satParam(clock);

  // orbit: radial, along track, cross track in 0.1 mm. The first resolution
  // has a wider first prefix block than the other two.
  require(u(2) == 3, "unexpected orbit terms");
  double radial = pc(10) * 1e-4;
  double along = pc(8) * 1e-4;
  double cross = pc(8) * 1e-4;
  m.orbit = satParam({radial, along, cross});

  // orbit velocity, optional, in 0.001 mm/s
  int velocityTerms = static_cast<int>(u(2));
  require(velocityTerms == 0 || velocityTerms == 3,
          "unexpected velocity terms");
  if (velocityTerms) {
    std::vector<double> velocity;
    for (int i = 0; i < 3; ++i)
      velocity.push_back(pc(10) * 1e-6);
    m.velocity = satParam(velocity);
  }

  // code biases
  m.codeResolution = pc(11) * 1e-4;
  m.codeBlocks.resize(pc(2, 0, 0, 64));
  for (auto &block : m.codeBlocks) {
    block.signals = signalMask();
    block.p0 = pc(2, 0, 0, 40);
  }
  m.codeReference = signalMask();

  // phase biases
  m.phaseSignals = signalMask();
  m.phaseRange = pc(5);
  m.phaseBits = pc(5);
  require(m.phaseBits > 0 && m.phaseBits <= 32, "bad phase bias width");
  m.phaseOverflowBits = pc(5);

  // satellite dependent global ionosphere inside ZM002: not used by the
  // supported services
  require(!flag(), "global satellite ionosphere is not supported");
  return m;
}

GridIonoMeta Parser::gridIonoMeta() {
  GridIonoMeta m;
  u(5); // number of low rate groups
  m.timing = satTimings(groups().lowRate.size());
  m.resolution = pc(4) * 1e-3;
  m.p0 = pc(2, 1, 5, 40);
  return m;
}

GridTropoMeta Parser::gridTropoMeta() {
  GridTropoMeta m;
  m.timing = timing();
  m.model = modelParams();
  m.components = mask(16); // bit 0 = dry
  require((m.components & ~7u) == 0, "unsupported troposphere component");
  for (int c = DRY; c <= TOTAL; ++c) {
    if (!(m.components >> c & 1))
      continue;
    m.resolution[c] = pc(8) * 1e-5;
    m.p0[c] = pc(2, 1, 5, 40);
  }
  return m;
}

RegIonoMeta Parser::regIonoMeta() {
  RegIonoMeta m;
  u(5); // number of low rate groups
  m.timing = satTimings(groups().lowRate.size());
  m.model = modelParams();
  require(!m.model.ints.empty(), "missing ionosphere model parameters");
  int coefficients = m.model.ints[0];
  require(coefficients == 1 || (coefficients >= 3 && coefficients <= 6),
          "unsupported ionosphere polynomial");
  m.resolution = pc(4) * 1e-3;
  // The order mask has one bit per total order: a00 alone is order 0 only,
  // adding a01/a10 gives order 1, anything from a11 on reaches order 2.
  size_t orders = coefficients == 1 ? 1 : coefficients == 3 ? 2 : 3;
  m.blocks = maskRiceDefs(orders, true);
  return m;
}

VtecMeta Parser::vtecMeta() {
  VtecMeta m;
  m.timing = timing();
  m.model = modelParams();
  m.encoder = pc(2, 1);
  require(m.encoder == 1, "unsupported VTEC encoder");
  m.resolution = pc(8) * 1e-5;
  return m;
}

RegTropoMeta Parser::regTropoMeta() {
  RegTropoMeta m;

  // Timing per region: highest region ID, then update/offset blocks, each with
  // a mask naming the regions it applies to.
  int maxRegion = pc(8) + 1;
  require(maxRegion <= 32, "too many regions");
  m.timing.resize(pc(3, 0, 0, 31) + 1);
  for (auto &t : m.timing) {
    t.interval = pc(6) + 1;
    t.offset = pc(6);
    auto mask = bitList(maxRegion);
    for (int i = 0; i < maxRegion; ++i)
      t.groups |= static_cast<uint32_t>(mask[i]) << i;
  }

  // one block per region, chained by a "more follows" flag
  do {
    TropoRegionMeta region;
    region.id = pc(8) + 1;
    region.lat = sint(11) * 0.1;
    region.lon = sint(12) * 0.1;
    region.height = sint(14);
    region.horizontalScale = 100e3 + pc(8) * 10e3;
    region.verticalScale = 100 + pc(8) * 10;
    region.components = mask(16);
    require((region.components & ~15u) == 0,
            "unsupported troposphere component");

    for (int c = DRY; c <= TOTAL; ++c) {
      if (!(region.components >> c & 1))
        continue;
      TropoCoefDef &def = region.coef[c];
      def.maxHorizontal = pc(2, 0, 0, kMaxOrder);
      def.maxVertical = pc(2, 0, 0, kMaxOrder);
      def.resolution = pc(8) * 1e-5;
      def.blocks = maskRiceDefs(def.maxHorizontal + 1, true);
      def.separateHeights = flag();
    }
    if (region.components >> MAPPING & 1) {
      region.mappingHorizontal = pc(2, 0, 0, kMaxOrder);
      region.mappingVertical = pc(2, 0, 0, kMaxOrder);
      region.mappingMaxElevation = static_cast<int>(u(6));
      region.mappingResolution = pc(8) * 1e-6;
      // The spec leaves the length of the parameter list implicit. Real
      // streams (orders 1 and 0) carry two parameters, which rules out a
      // triangle in the horizontal orders; (h + 1) * (v + 1) matches. Other
      // order combinations are unverified, but a wrong count would be caught
      // by the block size check.
      size_t parameters = static_cast<size_t>(region.mappingHorizontal + 1) *
                          (region.mappingVertical + 1);
      region.mappingBlocks = maskRiceDefs(parameters, true);
    }
    m.regions.push_back(std::move(region));
    require(m.regions.size() <= 32, "too many regions");
  } while (flag());
  return m;
}

// ---------------------------------------------------------------------------
// Grids
// ---------------------------------------------------------------------------

/// Reconstruct the points of one chain.
///
/// The network is encoded as a strip of roughly equilateral triangles, which
/// needs far fewer bits than absolute coordinates. The first two points are
/// sent directly (the second relative to the first). Every further point is the
/// third corner of a triangle over a "baseline", an edge between two points
/// already known. Only how much the triangle deviates from an equilateral one
/// is transmitted:
///
///     r1 ------- r2      baseline, length s12
///       \       /
///    s13 \     / s23     ds = s23 - s13
///          r3            ss = (s13 + s23) / 2 - s12
///
/// Four flags per point steer the walk through the network:
///  - use baseline: 1 = build on the current baseline, 0 = first take the next
///    one from the queue of pending baselines
///  - point position: which side of the baseline r3 lies (1 = left, seen from
///    r1 towards r2)
///  - add left / add right: queue the new edge on that side of r3 as a future
///    baseline
///
/// Geometry is done directly in the (latitude, longitude) plane in radians,
/// without any map projection, because that is what the encoder does. The angle
/// t is measured from the latitude axis towards the longitude axis, so "left"
/// means a smaller angle.
Chain Parser::chain(double resolution, bool &hasHeight) {
  int count = pc(5, 0, 0, kMaxGridPoints - 1) + 1;
  Chain c;
  c.points.resize(count);

  // first point, absolute
  int p = pc(4, 0, 0, 40);
  c.points[0].lat = rice(p) * resolution;
  c.points[0].lon = rice(p) * resolution;

  // all coordinate related integers of the other points share one bin size:
  // (dlat, dlon) of point 1, then (ds, ss) of every following point
  p = pc(4, 0, 0, 40);
  std::vector<double> v(2 * (count - 1));
  for (auto &x : v)
    x = rice(p) * resolution;

  // the flags come as four separate arrays, not interleaved per point
  size_t flags = count > 2 ? count - 2 : 0;
  auto useBaseline = bitList(flags);
  auto position = bitList(flags);
  auto addLeft = bitList(flags);
  auto addRight = bitList(flags);

  if (count > 1) {
    c.points[1].lat = c.points[0].lat + v[0];
    c.points[1].lon = c.points[0].lon + v[1];
  }

  struct Edge {
    int from, to;
  };
  std::vector<Edge> queue; // pending baselines, used first in first out
  size_t queueHead = 0;
  Edge base{0, 1};

  for (int i = 2; i < count; ++i) {
    size_t k = i - 2;
    if (!useBaseline[k]) {
      require(queueHead < queue.size(), "grid chain has no further baseline");
      base = queue[queueHead++];
    }
    const GridPoint &r1 = c.points[base.from];
    const GridPoint &r2 = c.points[base.to];
    double dLat = r2.lat - r1.lat, dLon = r2.lon - r1.lon;
    double s12 = std::hypot(dLat, dLon);
    double ds = v[2 * k + 2], ss = v[2 * k + 3];
    double s13 = ss + s12 - ds / 2;
    double s23 = s13 + ds;
    require(s12 > 0 && s13 > 0, "degenerate grid triangle");

    // angle at r1 from the law of cosines; clamp against rounding
    double cosAlpha = (s12 * s12 + s13 * s13 - s23 * s23) / (2 * s12 * s13);
    double alpha = std::acos(std::max(-1.0, std::min(1.0, cosAlpha)));
    double t = std::atan2(dLon, dLat) + (position[k] ? -alpha : alpha);

    c.points[i].lat = r1.lat + s13 * std::cos(t);
    c.points[i].lon = r1.lon + s13 * std::sin(t);

    // New baselines keep a consistent direction: the left edge runs from a
    // base point to r3, the right edge from r3 to the other base point. Which
    // base point is on the left depends on the side r3 is on.
    int left = position[k] ? base.from : base.to;
    int right = position[k] ? base.to : base.from;
    if (addLeft[k])
      queue.push_back({left, i});
    if (addRight[k])
      queue.push_back({i, right});
  }

  // optional heights: first absolute, then differences along the chain
  if (flag()) {
    hasHeight = true;
    double step = pc(5); // metres
    p = pc(4, 0, 0, 40);
    c.points[0].height = rice(p) * step;
    if (count > 1) {
      p = pc(4, 0, 0, 40);
      for (int i = 1; i < count; ++i)
        c.points[i].height = c.points[i - 1].height + rice(p) * step;
    }
  }

  // optional predictor indices, transmitted as backward distances - 1
  if (flag()) {
    for (int i = 3; i < count; ++i) {
      std::array<int, 3> abc;
      for (int &index : abc) {
        index = i - (pc(2) + 1);
        require(index >= 0, "bad grid predictor index");
      }
      c.predictors.push_back(abc);
    }
  }
  return c;
}

GridUpdate Parser::gridDefinition() {
  GridUpdate update;
  int grids = pc(4, 0, 0, 64);
  for (int g = 0; g < grids; ++g) {
    Grid grid;
    grid.id = pc(4) + 1;
    grid.iod = static_cast<int>(u(3));
    // coordinate resolution in radians: n * 10^-(m + 2)
    // The field table lists PC(2,1,0) for the exponent; real streams only
    // decode with PC(2,0).
    int m = pc(2, 0, 0, 30);
    int n = static_cast<int>(u(8));
    double resolution = n * std::pow(10.0, -(m + 2));
    int chains = pc(4, 0, 0, 255) + 1;
    for (int i = 0; i < chains; ++i) {
      grid.chains.push_back(chain(resolution, grid.hasHeight));
      require(grid.numPoints() <= kMaxGridPoints, "grid too large");
    }
    update.ids.push_back(grid.id);
    d_.grids_[grid.id] = std::move(grid);
  }
  return update;
}

LeapSecond Parser::leapSecond() {
  LeapSecond l;
  l.year = 2023 + pc(5);
  l.month = static_cast<int>(u(4)) + 1;
  l.current = 18 + sint(4);
  // sign and magnitude: negative zero withdraws an announcement
  bool negative = flag();
  int magnitude = static_cast<int>(u(1));
  if (!(negative && magnitude == 0))
    l.change = negative ? -magnitude : magnitude;
  return l;
}

} // namespace ssrz
