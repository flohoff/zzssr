#include "convert/observation.hpp"
#include "osr/atmosphere.hpp"
#include "osr/ionosphere.hpp"
#include "osr/satellite.hpp"
#include "osr/site.hpp"
#include "ssrz/signals.hpp"

#include <cmath>

namespace convert {

namespace {
/// A phase that was not observed for longer than this starts a new ambiguity.
constexpr double kMaxPhaseGap = 10;
} // namespace

std::optional<SatelliteObservation>
ObservationBuilder::satellite(const ssrz::SatId &sat, const gnss::GpsTime &t,
                              const gnss::Vec3 &station,
                              const gnss::Vec3 &geometry, BuildStats &stats) {
  // The newest corrections of which every part has arrived. Mixing an interval
  // that is still being received with older atmosphere would make jumps.
  const auto &lows = corrections_.lowRates(sat);
  const osr::LowRateEntry *low = nullptr;
  const osr::AtmosphereSet *set = nullptr;
  for (auto it = lows.rbegin(); it != lows.rend(); ++it) {
    if (t.since(it->time) < options_.minAge)
      continue;
    if (t.since(it->time) > options_.maxAge)
      break;
    const osr::AtmosphereSet *a = corrections_.atmosphere(it->time);
    if (a && corrections_.complete(*a, sat, gnss::toGeodetic(station))) {
      low = &*it;
      set = a;
      break;
    }
  }
  if (!low) {
    ++stats.noCorrections;
    return std::nullopt;
  }

  const eph::Ephemeris *ephemeris =
      ephemerides_.find(sat, low->data.iod, low->iodBits);
  if (!ephemeris || !ephemeris->healthy()) {
    ++stats.noEphemeris;
    return std::nullopt;
  }
  auto state = osr::satelliteState(*ephemeris, *low,
                                   corrections_.highRate(*low, t), t, geometry);
  if (!state) {
    ++stats.noEphemeris;
    return std::nullopt;
  }
  if (state->elevation < options_.elevationMask) {
    ++stats.belowMask;
    return std::nullopt;
  }

  // atmosphere and antenna effects are evaluated at the announced coordinates,
  // as the reference converter does; the metre between the frames does not
  // matter there
  osr::Ionosphere iono =
      osr::ionosphere(*set, *state, *ephemeris, *low, station, t);
  osr::Troposphere trop = osr::troposphere(set, *state, station, t);
  // without a value for every part the service sends, the satellite would be
  // modelled worse than the rest
  if ((set->metadata.gridIono && !iono.gridded) ||
      (set->metadata.regIono && !iono.regional)) {
    ++stats.noAtmosphere;
    return std::nullopt;
  }

  double windup = osr::phaseWindup(state->broadcast, state->velocity, station);
  auto [w, first] = windup_.try_emplace(sat);
  if (!first && std::fabs(t.since(w->second.time)) <= kMaxPhaseGap)
    windup = osr::unwrapCycles(windup, w->second.cycles);
  w->second = {t, windup};

  // geometry of the satellite antenna
  gnss::Vec3 axes[3];
  osr::satelliteAxes(state->broadcast, state->velocity, axes);
  using gnss::operator-;
  gnss::Vec3 toReceiver = gnss::unit(station - state->broadcast);

  SatelliteObservation obs{sat, state->elevation, {}, ephemeris->channel()};
  for (const ssrz::CodeBias &bias : low->data.code) {
    double frequency =
        ssrz::carrierFrequency(sat.sys, bias.signal, ephemeris->channel());
    auto code = osr::codeBias(*low, bias.signal);
    if (!code || frequency <= 0)
      continue;
    double wavelength = gnss::kSpeedOfLight / frequency;
    double delay = osr::ionosphereMetres(iono.total(), frequency);
    double common = state->common() + trop.total();
    // the ionosphere delays the code and advances the phase
    SignalObservation s{bias.signal, common + *code + delay, std::nullopt};
    if (auto phase = osr::phaseBias(*low, bias.signal, ephemeris->channel())) {
      double antenna = 0;
      if (options_.antennas) {
        int band = ssrz::signalName(sat.sys, bias.signal)[0] - '0';
        antenna =
            options_.antennas->phaseCorrection(sat, band, toReceiver, axes, t);
      }
      double cycles =
          (common + phase->metres - delay + antenna) / wavelength - windup;
      auto [a, isNew] = ambiguities_.try_emplace({sat, bias.signal});
      Ambiguity &amb = a->second;
      if (isNew || amb.slips != phase->slips ||
          std::fabs(t.since(amb.time)) > kMaxPhaseGap) {
        // keep the phase close to the code, which the output format requires
        amb.cycles = std::lround(s.code / wavelength - cycles);
        amb.slips = phase->slips;
        s.slip = true;
      }
      amb.time = t;
      s.phase = cycles + amb.cycles;
    }
    obs.signals.push_back(s);
  }
  if (obs.signals.empty())
    return std::nullopt;
  return obs;
}

std::vector<SatelliteObservation>
ObservationBuilder::build(const gnss::GpsTime &t, const gnss::Vec3 &station,
                          const DatumTransform &datum, BuildStats *stats) {
  using gnss::operator+;
  // where the antenna really is, in the frame of the satellite orbits
  gnss::Vec3 geometry =
      datum.apply(station, t) + osr::solidEarthTide(station, t);
  std::vector<SatelliteObservation> all;
  BuildStats local;
  BuildStats &counts = stats ? *stats : local;
  for (const ssrz::SatId &sat : corrections_.satellites()) {
    if (sat.sys != ssrz::GPS && sat.sys != ssrz::GAL && sat.sys != ssrz::GLO &&
        sat.sys != ssrz::BDS)
      continue;
    if (options_.excluded >> sat.sys & 1)
      continue;
    if (auto obs = satellite(sat, t, station, geometry, counts))
      all.push_back(std::move(*obs));
  }
  return all;
}

} // namespace convert
