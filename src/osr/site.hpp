#pragma once
/// \file
/// Effects of the station and of the antenna orientation.

#include "common/geodesy.hpp"
#include "common/gps_time.hpp"

namespace osr {

/// Displacement of the station by the solid Earth tide, ECEF [m].
///
/// The permanent (time independent) part of the tide is left out, as is the
/// convention for station coordinates and as the reference converter does.
gnss::Vec3 solidEarthTide(const gnss::Vec3 &station, const gnss::GpsTime &t);

/// Body axes x, y, z of a satellite in the attitude used by the corrections:
/// z towards the Earth, y along the inertial velocity (made perpendicular to
/// z), x completing the system. See phaseWindup().
/// \param satellite  position, ECEF [m]
/// \param velocity   in the Earth fixed frame [m/s]
void satelliteAxes(const gnss::Vec3 &satellite, const gnss::Vec3 &velocity,
                   gnss::Vec3 (&axes)[3]);

/// Carrier phase wind-up [cycles], in [-0.5, 0.5].
///
/// Circularly polarised signals gain phase when the antennas rotate against
/// each other. The provider's phase biases and clocks assume a particular
/// satellite attitude, so the same one has to be used. It is *not* the real,
/// Sun pointing yaw attitude: determined from output of the reference
/// converter, the satellite axes follow the orbit (antenna to the Earth, second
/// axis along the inertial velocity). The receiver antenna faces north.
///
/// The sign is that of the wind-up value the reference converter reports, which
/// is opposite to the usual textbook formula.
///
/// \param satellite  position, ECEF [m]
/// \param velocity   in the Earth fixed frame [m/s]
double phaseWindup(const gnss::Vec3 &satellite, const gnss::Vec3 &velocity,
                   const gnss::Vec3 &receiver);

/// Add whole cycles to `value` so that it follows `previous`.
double unwrapCycles(double value, double previous);

} // namespace osr
