/// \file
/// Correction messages ZM001..ZM007 and the stream information ZM009, ZM010.

#include "ssrz/parser.hpp"

#include <algorithm>

namespace ssrz {

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// Return the metadata block or report that it has not arrived yet.
template <class T> const T &need(const std::optional<T> &block) {
  if (!block)
    throw Pending{"metadata not yet received"};
  return *block;
}

/// Apply the gridded data predictor to the values of one chain.
///
/// Neighbouring stations see similar atmospheres, so instead of a value the
/// service may send its difference to a prediction from neighbours, which is
/// smaller and compresses better. In place: `v` holds the transmitted numbers
/// on entry and the grid values on return.
///
///  - the first valid number is a value as is
///  - the next two are predicted by that first value
///  - from then on the prediction is x[a] + x[b] - x[c] with the point indices
///    from the grid definition (a parallelogram over three neighbours)
///
/// An invalid number stays invalid, but later predictions may still refer to
/// that point; its prediction stands in for the missing value there.
void predict(const Chain &chain, double *v) {
  size_t n = chain.points.size();
  std::vector<double> x(n, 0.0); // values used for further predictions
  size_t first = 0;
  while (first < n && std::isnan(v[first]))
    ++first;
  if (first == n)
    return;
  x[first] = v[first];
  for (size_t i = first + 1; i < n; ++i) {
    double prediction = x[first];
    if (i - first >= 3) {
      const auto &abc = chain.predictors[i - 3];
      prediction = x[abc[0]] + x[abc[1]] - x[abc[2]];
    }
    bool valid = !std::isnan(v[i]);
    v[i] = valid ? prediction + v[i] : kNaN;
    x[i] = valid ? v[i] : prediction;
  }
}
} // namespace

const SatGroups &Parser::groups() const {
  if (!d_.groups_)
    throw Pending{"satellite groups not yet received"};
  return *d_.groups_;
}

std::vector<SatId>
Parser::groupSats(const std::vector<std::vector<SatId>> &groups) {
  auto mask = bitList(groups.size()); // one bit per group, first = group 0
  std::set<SatId> sats;
  for (size_t i = 0; i < groups.size(); ++i)
    if (mask[i])
      sats.insert(groups[i].begin(), groups[i].end());
  return {sats.begin(), sats.end()};
}

std::vector<SatId> Parser::activeSats(bool highRate, int time) {
  const SatGroups &g = groups();
  auto selected = groupSats(highRate ? g.highRate : g.lowRate);
  if (d_.lowRate_.empty())
    throw Pending{"no low rate message received yet"};

  // satellites that low rate messages can carry at all
  std::set<SatId> covered;
  for (const auto &group : g.lowRate)
    covered.insert(group.begin(), group.end());

  std::vector<SatId> sats;
  for (const SatId &s : selected) {
    if (!covered.count(s))
      continue;
    auto it = d_.lowRate_.find(s);
    // time tags wrap every 15 minutes
    if (it == d_.lowRate_.end() ||
        (time - it->second.time + 900) % 900 >= it->second.interval)
      throw Pending{"low rate message of this interval not received"};
    if (it->second.present)
      sats.push_back(s);
  }
  return sats;
}

std::vector<std::vector<double>>
Parser::satValues(const SatParam &param, const std::vector<SatId> &sats) {
  size_t components = param.resolution.size();
  std::vector<std::vector<double>> values(
      sats.size(), std::vector<double>(components, kNaN));

  // Outer loop over components, inner over Rice blocks: all radial values of
  // all blocks come before the first along track value.
  for (size_t c = 0; c < components; ++c) {
    for (const SatRiceDef &block : param.blocks) {
      std::vector<size_t> members;
      for (size_t i = 0; i < sats.size(); ++i)
        if (block.systems >> sats[i].sys & 1)
          members.push_back(i);
      if (members.empty())
        continue; // an empty block is not transmitted at all
      std::vector<double> v(members.size());
      riceBlock(block.p0[c], param.resolution[c], v.size(), v.data());
      for (size_t k = 0; k < members.size(); ++k)
        values[members[k]][c] = v[k];
    }
  }
  return values;
}

HighRate Parser::highRate() {
  const HighRateMeta &m = need(d_.meta_.highRate);
  HighRate msg;
  msg.time = static_cast<int>(u(10));
  auto sats = activeSats(true, msg.time);
  auto clock = satValues(m.clock, sats);
  auto orbit = satValues(m.orbit, sats);
  for (size_t i = 0; i < sats.size(); ++i)
    msg.sats.push_back({sats[i], clock[i], orbit[i]});
  return msg;
}

LowRate Parser::lowRate() {
  LowRate msg;
  msg.iod = static_cast<int>(u(2));
  msg.announce = flag();
  if (msg.iod != d_.meta_.iod)
    throw Pending{"metadata for this IOD not yet received"};
  const LowRateMeta &m = need(d_.meta_.lowRate);
  msg.time = static_cast<int>(u(10));

  // Satellite selection happens in two steps: the group mask gives the
  // candidates, the satellite mask says which of them are actually present.
  auto candidates = groupSats(groups().lowRate);
  auto present = bitList(candidates.size());
  // one stream wide update interval; services use a single timing block
  int interval = m.timing.empty() ? 1 : std::max(1, m.timing[0].interval);
  std::vector<SatId> sats;
  for (size_t i = 0; i < candidates.size(); ++i) {
    d_.lowRate_[candidates[i]] = {msg.time, interval, present[i]};
    if (present[i])
      sats.push_back(candidates[i]);
  }

  msg.sats.resize(sats.size());
  for (size_t i = 0; i < sats.size(); ++i) {
    msg.sats[i].sat = sats[i];
    msg.sats[i].iod = static_cast<int>(u(m.iodBits[sats[i].sys]));
  }

  auto clock = satValues(m.clock, sats);
  auto orbit = satValues(m.orbit, sats);
  auto velocity = satValues(m.velocity, sats);
  for (size_t i = 0; i < sats.size(); ++i) {
    msg.sats[i].clock = clock[i];
    msg.sats[i].orbit = orbit[i];
    msg.sats[i].velocity = velocity[i];
  }

  // Code biases: each Rice block is one long list of all transmitted signals
  // it contains, ordered by GNSS, then signal, then satellite: the first
  // signal of every GPS satellite, the second signal of every GPS satellite,
  // and so on. (The wording of the spec suggests satellite before signal, but
  // real streams only match the reference decoder this way. Phase biases
  // below are ordered by satellite first.)
  for (const SignalRiceDef &block : m.codeBlocks) {
    std::vector<std::pair<size_t, int>> entries; // satellite index, signal
    for (int sys = 0; sys < kNumGnss; ++sys) {
      uint32_t mask = block.signals[sys] & ~m.codeReference[sys];
      for (int bit = 0; bit < 32; ++bit) {
        if (!(mask >> bit & 1))
          continue;
        for (size_t i = 0; i < sats.size(); ++i)
          if (sats[i].sys == sys)
            entries.emplace_back(i, bit);
      }
    }
    if (entries.empty())
      continue;
    std::vector<double> v(entries.size());
    riceBlock(block.p0, m.codeResolution, v.size(), v.data());
    for (size_t k = 0; k < entries.size(); ++k)
      msg.sats[entries[k].first].code.push_back({entries[k].second, v[k]});
  }
  // add the reference signals (zero by definition) and sort by signal
  for (SatLowRate &s : msg.sats) {
    for (int bit = 0; bit < 32; ++bit)
      if (m.codeReference[s.sat.sys] >> bit & 1)
        s.code.push_back({bit, 0.0});
    std::sort(s.code.begin(), s.code.end(),
              [](const CodeBias &a, const CodeBias &b) {
                return a.signal < b.signal;
              });
  }

  // Phase biases are not Rice coded: fixed width, each preceded by a validity
  // flag and followed by the unary discontinuity counter.
  double step = std::ldexp(static_cast<double>(m.phaseRange), -m.phaseBits);
  for (SatLowRate &s : msg.sats) {
    for (int bit = 0; bit < 32; ++bit) {
      if (!(m.phaseSignals[s.sat.sys] >> bit & 1) || !flag())
        continue;
      double value = u(m.phaseBits) * step;
      int discontinuity = pc(1);
      s.phase.push_back({bit, value, discontinuity});
    }
  }
  return msg;
}

std::vector<double> Parser::gridData(const Grid &grid, double resolution,
                                     int p0) {
  std::vector<double> values(grid.numPoints(), kNaN);
  double *out = values.data();
  // each chain is coded on its own
  for (const Chain &chain : grid.chains) {
    size_t n = chain.points.size();
    bool predicted = flag();
    if (!predicted) {
      riceBlock(p0, resolution, n, out);
    } else {
      require(n < 4 || chain.predictors.size() == n - 3,
              "grid has no predictor points");
      // The first (absolute) value is typically much larger than the following
      // differences, so it gets a Rice block of its own.
      riceBlock(p0, resolution, 1, out);
      if (n > 1)
        riceBlock(p0, resolution, n - 1, out + 1);
      predict(chain, out);
    }
    out += n;
  }
  return values;
}

GridIono Parser::gridIono() {
  const GridIonoMeta &m = need(d_.meta_.gridIono);
  GridIono msg;
  msg.time = static_cast<int>(u(10));
  msg.gridId = pc(4) + 1;
  msg.gridIod = static_cast<int>(u(3));
  const Grid *grid = d_.grid(msg.gridId);
  if (!grid || grid->iod != msg.gridIod)
    throw Pending{"grid definition not yet received"};
  for (const SatId &sat : activeSats(false, msg.time))
    msg.sats.push_back({sat, gridData(*grid, m.resolution, m.p0)});
  return msg;
}

GridTropo Parser::gridTropo() {
  const GridTropoMeta &m = need(d_.meta_.gridTropo);
  GridTropo msg;
  msg.time = static_cast<int>(u(10));
  msg.gridId = pc(4) + 1;
  msg.gridIod = static_cast<int>(u(3));
  const Grid *grid = d_.grid(msg.gridId);
  if (!grid || grid->iod != msg.gridIod)
    throw Pending{"grid definition not yet received"};
  for (int c = DRY; c <= TOTAL; ++c)
    if (m.components >> c & 1)
      msg.components[c] = gridData(*grid, m.resolution[c], m.p0[c]);
  return msg;
}

RegIono Parser::regIono() {
  const RegIonoMeta &m = need(d_.meta_.regIono);
  RegIono msg;
  msg.time = static_cast<int>(u(10));
  auto sats = activeSats(false, msg.time);

  // Polynomial coefficients a(l,m) in storage order, with their total order.
  // a00 | a01 a10 | a11 a02 a20
  static const int kOrder[6] = {0, 1, 1, 2, 2, 2};
  size_t coefficients = m.model.ints[0];
  for (const SatId &s : sats)
    msg.sats.push_back({s, std::vector<double>(coefficients, kNaN)});

  // Each Rice block covers some orders. Inside a block the values are sorted by
  // coefficient first and satellite second: a00 of all satellites, then a01 of
  // all satellites, and so on.
  for (const MaskRiceDef &block : m.blocks) {
    std::vector<size_t> members;
    for (size_t c = 0; c < coefficients; ++c)
      if (block.mask[kOrder[c]])
        members.push_back(c);
    if (members.empty() || sats.empty())
      continue;
    std::vector<double> v(members.size() * sats.size());
    riceBlock(block.p0, m.resolution, v.size(), v.data());
    size_t k = 0;
    for (size_t c : members)
      for (auto &s : msg.sats)
        s.values[c] = v[k++];
  }
  return msg;
}

Vtec Parser::vtec() {
  const VtecMeta &m = need(d_.meta_.vtec);
  Vtec msg;
  msg.time = static_cast<int>(u(10));
  if (!flag())
    return msg; // the service has no valid model at the moment
  require(!m.model.ints.empty(), "missing VTEC model parameters");
  int count = m.model.ints[0];
  require(count >= 0 && count <= 1024, "bad VTEC coefficient count");
  // Unlike the other corrections there is a single bin size for the message,
  // with a fixed offset of 10, and no Rice block structure.
  int p = 10 + pc(3, 1, 0, 30);
  for (int i = 0; i < count; ++i)
    msg.coef.push_back(rice(p, true) * m.resolution);
  return msg;
}

RegTropo Parser::regTropo() {
  const RegTropoMeta &m = need(d_.meta_.regTropo);
  RegTropo msg;
  msg.time = static_cast<int>(u(10));

  // Regions follow each other, chained by a "more follows" flag.
  do {
    RegionTropo region;
    region.id = pc(8) + 1;
    const TropoRegionMeta *meta = nullptr;
    for (const auto &r : m.regions)
      if (r.id == region.id)
        meta = &r;
    require(meta, "troposphere region without metadata");

    for (int c = DRY; c <= TOTAL; ++c) {
      if (!(meta->components >> c & 1))
        continue;
      const TropoCoefDef &def = meta->coef[c];
      int orders = def.maxHorizontal + 1;
      size_t horizontal = orders * (orders + 1) / 2;
      size_t heights = def.maxVertical + 1;
      region.coef[c].assign(horizontal * heights, kNaN);

      // With separate height blocks the definition list is repeated for each
      // height order; otherwise one pass covers all of them.
      size_t passes = def.separateHeights ? heights : 1;
      for (size_t pass = 0; pass < passes; ++pass) {
        for (const MaskRiceDef &block : def.blocks) {
          // destination index of every value in this block, see RegionTropo
          std::vector<size_t> index;
          size_t from = def.separateHeights ? pass : 0;
          size_t to = def.separateHeights ? pass + 1 : heights;
          for (size_t k = from; k < to; ++k)
            for (int o = 0; o < orders; ++o)
              if (block.mask[o])
                for (int j = 0; j <= o; ++j)
                  index.push_back(k * horizontal + o * (o + 1) / 2 + j);
          if (index.empty())
            continue;
          std::vector<double> v(index.size());
          riceBlock(block.p0, def.resolution, v.size(), v.data());
          for (size_t i = 0; i < index.size(); ++i)
            region.coef[c][index[i]] = v[i];
        }
      }
    }

    if (meta->components >> MAPPING & 1) {
      for (const MaskRiceDef &block : meta->mappingBlocks) {
        if (region.mapping.empty())
          region.mapping.assign(block.mask.size(), kNaN);
        std::vector<size_t> index;
        for (size_t i = 0; i < block.mask.size(); ++i)
          if (block.mask[i])
            index.push_back(i);
        if (index.empty())
          continue;
        std::vector<double> v(index.size());
        riceBlock(block.p0, meta->mappingResolution, v.size(), v.data());
        for (size_t i = 0; i < index.size(); ++i)
          region.mapping[index[i]] = v[i];
      }
    }
    msg.regions.push_back(std::move(region));
    require(msg.regions.size() <= 32, "too many regions");
  } while (flag());
  return msg;
}

TimeTag Parser::timeTag() {
  TimeTag t;
  t.type = pc(2, 1);
  switch (t.type) {
  case 0: // within the hour, 30 s steps
    t.seconds = static_cast<int>(u(7)) * 30;
    break;
  case 1: // within the hour, 5 s steps
    t.seconds = static_cast<int>(u(10)) * 5;
    break;
  case 2: // within 15 minutes
    t.seconds = static_cast<int>(u(10));
    break;
  case 3: // within the hour
    t.seconds = static_cast<int>(u(12));
    break;
  case 4: // within the day
    t.seconds = static_cast<int>(u(17));
    break;
  case 5: // within the GPS week
    t.seconds = static_cast<int>(u(20));
    break;
  case 6: // full GPS time
    t.week = static_cast<int>(u(12));
    t.seconds = static_cast<int>(u(20));
    break;
  default:
    throw DecodeError{"unsupported time tag"};
  }
  return t;
}

StreamId Parser::streamId() {
  StreamId s;
  s.version = static_cast<int>(u(3)) + 1;
  s.provider = pc(8);
  s.stream = pc(8);
  // Optional extension blocks, each announced by a non zero tag and prefixed
  // by its size in bytes, so that they can be skipped.
  while (pc(8)) {
    int bytes = pc(8, 0, 0, 4096);
    for (int i = 0; i < bytes; ++i)
      u(8);
  }
  return s;
}

} // namespace ssrz
