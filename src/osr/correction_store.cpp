#include "osr/correction_store.hpp"
#include "osr/grid_interpolation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace osr {

namespace {

/// Insert keeping the list sorted by time. A repeated message replaces the
/// earlier one; entries older than the history length are dropped.
template <class Entry>
void insert(std::deque<Entry> &list, Entry entry, double history) {
  auto it = std::find_if(list.begin(), list.end(),
                         [&](const Entry &e) { return entry.time <= e.time; });
  if (it != list.end() && it->time == entry.time)
    *it = std::move(entry);
  else
    list.insert(it, std::move(entry));
  while (list.back().time.since(list.front().time) > history)
    list.pop_front();
}

template <class Entry>
const std::deque<Entry> &
entries(const std::map<ssrz::SatId, std::deque<Entry>> &map,
        const ssrz::SatId &sat) {
  static const std::deque<Entry> none;
  auto it = map.find(sat);
  return it == map.end() ? none : it->second;
}

} // namespace

void CorrectionStore::add(const ssrz::Message &message,
                          const ssrz::Metadata &metadata,
                          const GridLookup &grids) {
  if (const auto *tag = std::get_if<ssrz::TimeTag>(&message)) {
    // only the full form (week and time of week) is unambiguous
    if (tag->week >= 0)
      reference_ = gnss::GpsTime::fromWeekTow(tag->week, tag->seconds);
  } else if (const auto *low = std::get_if<ssrz::LowRate>(&message)) {
    if (reference_ && metadata.lowRate)
      addLowRate(*low, *metadata.lowRate);
  } else if (const auto *high = std::get_if<ssrz::HighRate>(&message)) {
    if (reference_)
      addHighRate(*high);
  } else if (!reference_) {
    return;
  } else if (const auto *vtec = std::get_if<ssrz::Vtec>(&message)) {
    atmosphereAt(vtec->time, metadata).vtec = *vtec;
  } else if (const auto *iono = std::get_if<ssrz::RegIono>(&message)) {
    AtmosphereSet &set = atmosphereAt(iono->time, metadata);
    for (const ssrz::SatValues &s : iono->sats)
      set.regionalIono[s.sat] = s.values;
  } else if (const auto *trop = std::get_if<ssrz::RegTropo>(&message)) {
    atmosphereAt(trop->time, metadata).regionalTropo = *trop;
  } else {
    // gridded corrections need the grid they belong to
    const auto *gridIono = std::get_if<ssrz::GridIono>(&message);
    const auto *gridTropo = std::get_if<ssrz::GridTropo>(&message);
    if ((!gridIono && !gridTropo) || !grids)
      return;
    int id = gridIono ? gridIono->gridId : gridTropo->gridId;
    int iod = gridIono ? gridIono->gridIod : gridTropo->gridIod;
    auto &cached = grids_[id];
    if (!cached || cached->iod != iod) {
      const ssrz::Grid *g = grids(id);
      if (!g || g->iod != iod)
        return;
      cached = std::make_shared<const ssrz::Grid>(*g);
    }
    int tag = gridIono ? gridIono->time : gridTropo->time;
    GridData &data = atmosphereAt(tag, metadata).grids[id];
    data.grid = cached;
    if (gridIono)
      for (const ssrz::SatValues &s : gridIono->sats)
        data.iono[s.sat] = s.values;
    else
      for (const auto &[component, values] : gridTropo->components)
        data.tropo[component] = values;
  }
}

AtmosphereSet &CorrectionStore::atmosphereAt(int tag,
                                             const ssrz::Metadata &metadata) {
  gnss::GpsTime time = gnss::resolveTimeTag(tag, *reference_);
  auto it =
      std::find_if(atmosphere_.begin(), atmosphere_.end(),
                   [&](const AtmosphereSet &s) { return time <= s.time; });
  if (it == atmosphere_.end() || !(it->time == time)) {
    it = atmosphere_.insert(it, AtmosphereSet{});
    it->time = time;
  }
  it->metadata = metadata;
  // drop sets that are too old, but never the one just asked for
  while (atmosphere_.back().time.since(atmosphere_.front().time) > history_ &&
         !(atmosphere_.front().time == time))
    atmosphere_.pop_front();
  // erasing invalidates iterators, so search again
  return *std::find_if(atmosphere_.begin(), atmosphere_.end(),
                       [&](const AtmosphereSet &x) { return x.time == time; });
}

const AtmosphereSet *
CorrectionStore::atmosphere(const gnss::GpsTime &start) const {
  for (const AtmosphereSet &s : atmosphere_)
    if (s.time == start)
      return &s;
  return nullptr;
}

ContinuousPhaseBias CorrectionStore::continuous(const ssrz::SatId &sat,
                                                const ssrz::PhaseBias &bias,
                                                double range,
                                                const gnss::GpsTime &t) {
  auto [it, isNew] = phase_.try_emplace({sat, bias.signal});
  PhaseState &s = it->second;
  double cycles = bias.value;
  if (!isNew) {
    // The transmitted value is the bias modulo the cycle range. Choose the
    // multiple of the range that is closest to the previous value.
    double unwrapped =
        bias.value + range * std::round((s.cycles - bias.value) / range);
    // The discontinuity counter rises when the provider had an overflow or a
    // real cycle slip; without a rise the bias is continuous, even if it moved
    // quite far. With a rise the two cases are told apart by the step: a bias
    // that continues smoothly after unwrapping was an overflow.
    bool event = bias.discontinuity > s.discontinuity;
    if (std::fabs(t.since(s.time)) <= kMaxPhaseGap &&
        (!event || std::fabs(unwrapped - s.cycles) <= kMaxPhaseStep))
      cycles = unwrapped;
    else
      ++s.slips;
  }
  s.time = t;
  s.cycles = cycles;
  s.discontinuity = bias.discontinuity;
  return {bias.signal, cycles, s.slips};
}

void CorrectionStore::addLowRate(const ssrz::LowRate &m,
                                 const ssrz::LowRateMeta &meta) {
  gnss::GpsTime time = gnss::resolveTimeTag(m.time, *reference_);
  int interval = meta.timing.empty() ? 1 : std::max(1, meta.timing[0].interval);
  for (const ssrz::SatLowRate &sat : m.sats) {
    LowRateEntry e{time, interval, sat, meta.iodBits[sat.sat.sys], {}};
    // continuity is only tracked forward in time
    const auto &known = lowRates(sat.sat);
    if (!known.empty() && time <= known.back().time) {
      if (time == known.back().time)
        continue; // repetition
    }
    for (const ssrz::PhaseBias &b : sat.phase)
      e.phase.push_back(continuous(sat.sat, b, meta.phaseRange, time));
    insert(low_[sat.sat], std::move(e), history_);
  }
  forgetGone(time);
}

void CorrectionStore::forgetGone(const gnss::GpsTime &now) {
  // a satellite the service stopped sending would else be listed for ever
  for (auto it = low_.begin(); it != low_.end();)
    it = now.since(it->second.back().time) > history_ ? low_.erase(it)
                                                      : std::next(it);
  for (auto it = high_.begin(); it != high_.end();)
    it = now.since(it->second.back().time) > history_ ? high_.erase(it)
                                                      : std::next(it);
}

void CorrectionStore::addHighRate(const ssrz::HighRate &m) {
  gnss::GpsTime time = gnss::resolveTimeTag(m.time, *reference_);
  for (const ssrz::SatHighRate &sat : m.sats)
    insert(high_[sat.sat], HighRateEntry{time, sat}, history_);
}

bool CorrectionStore::complete(const AtmosphereSet &set, const ssrz::SatId &sat,
                               const gnss::LatLonHeight &at,
                               GridFailure *why) const {
  const ssrz::Metadata &m = set.metadata;
  if ((m.vtec && !set.vtec) || (m.regTropo && !set.regionalTropo) ||
      (m.regIono && !set.regionalIono.count(sat)))
    return false;
  if (!m.gridIono && !m.gridTropo)
    return true;
  // the grid with the station closest to the position, among all seen so far
  int nearest = 0;
  double best = std::numeric_limits<double>::max();
  for (const auto &[id, grid] : grids_) {
    for (const ssrz::Chain &chain : grid->chains) {
      for (const ssrz::GridPoint &p : chain.points) {
        double d =
            std::hypot(p.lat - at.lat, (p.lon - at.lon) * std::cos(at.lat));
        if (d < best) {
          best = d;
          nearest = id;
        }
      }
    }
  }
  auto data = set.grids.find(nearest);
  if (data == set.grids.end())
    return false;
  if (!((!m.gridIono || data->second.iono.count(sat)) &&
        (!m.gridTropo || !data->second.tropo.empty())))
    return false;
  // The values must also give a result where the ionosphere is evaluated,
  // else the satellite would be unusable although the set looks complete.
  if (m.gridIono) {
    std::vector<GridValues> candidates;
    for (const auto &[id, g] : set.grids) {
      auto values = g.iono.find(sat);
      candidates.push_back(
          {g.grid.get(), values != g.iono.end() ? &values->second : nullptr});
    }
    if (!interpolate(candidates, at, kMaxStationDistance, why))
      return false;
  }
  return true;
}

std::vector<ssrz::SatId> CorrectionStore::satellites() const {
  std::vector<ssrz::SatId> all;
  for (const auto &[sat, entries] : low_)
    all.push_back(sat);
  return all;
}

CorrectionStore::Usable CorrectionStore::usable(const ssrz::SatId &sat,
                                                const gnss::GpsTime &t,
                                                const gnss::LatLonHeight &at,
                                                double minAge,
                                                double maxAge) const {
  const auto &lows = lowRates(sat);
  GridFailure skipped = GridFailure::None;
  for (auto it = lows.rbegin(); it != lows.rend(); ++it) {
    if (t.since(it->time) < minAge)
      continue;
    if (t.since(it->time) > maxAge)
      break;
    const AtmosphereSet *a = atmosphere(it->time);
    GridFailure why = GridFailure::None;
    if (a && complete(*a, sat, at, &why))
      return {&*it, a};
    if (skipped == GridFailure::None)
      skipped = why; // the first one found, newest first
  }
  Usable none;
  none.skipped = skipped;
  return none;
}

const LowRateEntry *CorrectionStore::lowRate(const ssrz::SatId &sat,
                                             const gnss::GpsTime &t,
                                             double maxAge) const {
  const auto &list = lowRates(sat);
  for (auto it = list.rbegin(); it != list.rend(); ++it)
    if (it->time <= t)
      return t.since(it->time) <= maxAge ? &*it : nullptr;
  return nullptr;
}

const HighRateEntry *CorrectionStore::highRate(const LowRateEntry &low,
                                               const gnss::GpsTime &t) const {
  const auto &list = highRates(low.data.sat);
  for (auto it = list.rbegin(); it != list.rend(); ++it) {
    double offset = it->time.since(low.time);
    if (it->time <= t && offset >= 0 && offset < low.interval)
      return &*it;
  }
  return nullptr;
}

const std::deque<LowRateEntry> &
CorrectionStore::lowRates(const ssrz::SatId &sat) const {
  return entries(low_, sat);
}

const std::deque<HighRateEntry> &
CorrectionStore::highRates(const ssrz::SatId &sat) const {
  return entries(high_, sat);
}

} // namespace osr
