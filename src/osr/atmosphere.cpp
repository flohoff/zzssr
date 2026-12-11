#include "osr/atmosphere.hpp"
#include "osr/grid_interpolation.hpp"
#include "osr/ionosphere.hpp"

#include <limits>

namespace osr {

namespace {

/// Index of the region whose ground point is closest to the receiver.
const ssrz::RegionTropo *nearestRegion(const AtmosphereSet &set,
                                       const gnss::LatLonHeight &at,
                                       const ssrz::TropoRegionMeta *&meta) {
  const ssrz::RegionTropo *best = nullptr;
  double bestDistance = std::numeric_limits<double>::max();
  for (const ssrz::RegionTropo &data : set.regionalTropo->regions) {
    for (const ssrz::TropoRegionMeta &m : set.metadata.regTropo->regions) {
      if (m.id != data.id)
        continue;
      double north = gnss::radians(m.lat) - at.lat;
      double east = (gnss::radians(m.lon) - at.lon) * std::cos(at.lat);
      double d = std::hypot(north, east);
      if (d < bestDistance) {
        bestDistance = d;
        best = &data;
        meta = &m;
      }
    }
  }
  return best;
}

} // namespace

Ionosphere ionosphere(const AtmosphereSet &set, const SatelliteState &state,
                      const eph::Ephemeris &ephemeris, const LowRateEntry &low,
                      const Vec3 &receiver, const gnss::GpsTime &t) {
  const ssrz::SatId sat = low.data.sat;
  Ionosphere iono;

  if (set.vtec && set.metadata.vtec && !set.vtec->coef.empty())
    iono.global = globalIonosphere(*set.metadata.vtec, *set.vtec, receiver,
                                   state.seen, t);

  auto regional = set.regionalIono.find(sat);
  if (regional != set.regionalIono.end() && set.metadata.regIono) {
    const ssrz::RegIonoMeta &meta = *set.metadata.regIono;
    auto start =
        satelliteState(ephemeris, low, nullptr, set.time, regionalOrigin(meta));
    if (start)
      iono.regional = regionalIonosphere(meta, regional->second, receiver,
                                         state.seen, start->seen, t, set.time);
  }

  std::vector<GridValues> grids;
  for (const auto &[id, g] : set.grids) {
    auto values = g.iono.find(sat);
    grids.push_back(
        {g.grid.get(), values != g.iono.end() ? &values->second : nullptr});
  }
  if (auto vertical = interpolate(grids, gnss::toGeodetic(receiver),
                                  kMaxStationDistance, &iono.gridFailure))
    iono.gridded = *vertical * gridMapping(receiver, state.seen);
  return iono;
}

Troposphere troposphere(const AtmosphereSet *set, const SatelliteState &state,
                        const Vec3 &receiver, const gnss::GpsTime &t) {
  gnss::LatLonHeight at = gnss::toGeodetic(receiver);
  Troposphere trop;
  trop.zenith = modelZenithDelay(at, t);
  Mapping m = mappingFunction(at, state.elevation, t);
  trop.slantDry = trop.zenith.dry * m.dry;
  trop.slantWet = trop.zenith.wet * m.wet;
  if (!set)
    return trop;
  // the model delay each component's scale factor refers to
  const double slant[3] = {trop.slantDry, trop.slantWet,
                           trop.slantDry + trop.slantWet};

  if (set->regionalTropo && set->metadata.regTropo) {
    const ssrz::TropoRegionMeta *meta = nullptr;
    if (const auto *data = nearestRegion(*set, at, meta)) {
      TropoScales s = regionalScales(*meta, *data, at);
      for (int c = 0; c < 3; ++c)
        trop.regional += s[c] * slant[c];
      trop.hasRegional = true;
    }
  }

  for (int c = ssrz::DRY; c <= ssrz::TOTAL; ++c) {
    std::vector<GridValues> grids;
    for (const auto &[id, g] : set->grids) {
      auto values = g.tropo.find(c);
      grids.push_back(
          {g.grid.get(), values != g.tropo.end() ? &values->second : nullptr});
    }
    if (auto scale = interpolate(grids, at)) {
      trop.gridded += *scale * slant[c];
      trop.hasGridded = true;
    }
  }
  return trop;
}

} // namespace osr
