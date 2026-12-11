#pragma once
/// \file
/// All atmospheric corrections of one update interval, evaluated for a
/// satellite and a receiver position.

#include "eph/ephemeris_store.hpp"
#include "osr/correction_store.hpp"
#include "osr/grid_interpolation.hpp"
#include "osr/satellite.hpp"
#include "osr/troposphere.hpp"

#include <optional>

namespace osr {

/// Ionosphere of one line of sight, in TECU along the path. A stage the service
/// sends but that has no value here is empty.
struct Ionosphere {
  std::optional<double> global, regional, gridded;
  GridFailure gridFailure = GridFailure::None; ///< why `gridded` is empty
  double total() const {
    return global.value_or(0) + regional.value_or(0) + gridded.value_or(0);
  }
};

/// Troposphere of one line of sight.
struct Troposphere {
  ZenithDelay zenith;  ///< a priori model
  double slantDry = 0; ///< model, mapped to the elevation [m]
  double slantWet = 0;
  double regional = 0;      ///< correction from ZM007 [m]
  double gridded = 0;       ///< correction from ZM004 [m]
  bool hasRegional = false; ///< ZM007 received
  bool hasGridded = false;  ///< ZM004 values near the receiver
  double total() const { return slantDry + slantWet + regional + gridded; }
};

/// \param set       corrections of the interval `low` belongs to
/// \param state     the satellite at time t as seen from the receiver
/// \param ephemeris and low: needed for the satellite position at the start of
///                  the interval, which fixes the regional ionosphere model
Ionosphere ionosphere(const AtmosphereSet &set, const SatelliteState &state,
                      const eph::Ephemeris &ephemeris, const LowRateEntry &low,
                      const Vec3 &receiver, const gnss::GpsTime &t);

/// `set` may be null; then only the model is evaluated.
Troposphere troposphere(const AtmosphereSet *set, const SatelliteState &state,
                        const Vec3 &receiver, const gnss::GpsTime &t);

} // namespace osr
