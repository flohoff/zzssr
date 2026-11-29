#pragma once
/// \file
/// The satellite dependent part of a modelled observation.
///
/// An observation of a virtual reference station is assembled as
///
///     code  = range + clocks + code bias  + atmosphere + other effects
///     phase = range + clocks + phase bias - ionosphere + ... (+ ambiguity)
///
/// Every term returned here already carries the sign with which it is *added*
/// to the observation, in metres. Note that this is the negative of what the
/// correction stream transmits: SSRZ values are meant to be added to real
/// measurements to remove an error, while a synthetic observation has to
/// contain that error.

#include "common/geodesy.hpp"
#include "common/gps_time.hpp"
#include "eph/ephemeris_store.hpp"
#include "osr/correction_store.hpp"

#include <optional>

namespace osr {

using gnss::kSpeedOfLight;
using gnss::Vec3;

/// Geometry and clock of one satellite as seen by the receiver at one epoch.
struct SatelliteState {
  Vec3 broadcast; ///< broadcast position at transmit time, ECEF [m]
  Vec3 position;  ///< the same with the orbit correction applied [m]
  Vec3 velocity;  ///< broadcast velocity in the Earth fixed frame [m/s]
  gnss::GpsTime transmitTime;
  /// Broadcast position in the Earth fixed frame of the *reception* time: the
  /// origin of all directions between receiver and satellite.
  Vec3 seen;
  /// Geometric range from `position` to the receiver, including the rotation of
  /// the Earth during the signal travel time [m].
  double range = 0;
  /// Direction at the receiver, with the Earth rotation taken into account.
  double azimuth = 0, elevation = 0; ///< [rad]

  double broadcastClock = 0; ///< broadcast satellite clock incl. relativity
  double lowRateClock = 0;   ///< correction from ZM002
  double highRateClock = 0;  ///< correction from ZM001, 0 if none
  /// Effect of the orbit correction on the range. Already part of `range`.
  double orbit = 0;
  /// Relativistic delay of the signal in the Earth's gravity field.
  double shapiro = 0;

  /// Everything that is common to all signals.
  double common() const {
    return range + broadcastClock + lowRateClock + highRateClock + shapiro;
  }
};

/// Compute the satellite state for reception time t at `receiver` (ECEF, in the
/// frame of the corrections).
///
/// The virtual receiver has a perfect clock, so the transmit time is the
/// reception time minus the travel time, found by iteration. Returns nothing if
/// the ephemeris yields no usable position.
std::optional<SatelliteState> satelliteState(const eph::Ephemeris &ephemeris,
                                             const LowRateEntry &low,
                                             const HighRateEntry *high,
                                             const gnss::GpsTime &t,
                                             const Vec3 &receiver);

/// Orbit correction as a vector in ECEF. The three components are given in a
/// frame that moves with the satellite: along track (velocity direction), cross
/// track (normal of the orbital plane) and radial (completing the system,
/// roughly away from the Earth).
Vec3 orbitCorrection(const Vec3 &position, const Vec3 &velocity,
                     const Vec3 &radialAlongCross);

/// Range between satellite and receiver positions given in the Earth fixed
/// frame of their own instants, i.e. including the Earth rotation term [m].
double geometricRange(const Vec3 &satellite, const Vec3 &receiver);

/// Code bias of a signal [m]; nothing if the stream gives none.
std::optional<double> codeBias(const LowRateEntry &low, int signal);

/// Phase bias of a signal.
struct PhaseTerm {
  double metres;
  int slips; ///< see ContinuousPhaseBias::slips
};
/// Nothing if the stream gives none or the carrier frequency is unknown.
/// \param channel  GLONASS frequency channel
std::optional<PhaseTerm> phaseBias(const LowRateEntry &low, int signal,
                                   int channel = 0);

} // namespace osr
