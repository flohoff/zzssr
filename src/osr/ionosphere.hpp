#pragma once
/// \file
/// Slant ionospheric delay from the SSRZ correction stages.
///
/// All stages describe the electron content as seen vertically, on a thin shell
/// above a *spherical* Earth of 6370 km radius. The line of sight crosses the
/// shell at the pierce point; the mapping factor turns the vertical value there
/// into the slant value. The results are in TEC units (TECU); the delay in
/// metres depends on the signal frequency.
///
/// Receiver and satellite positions are ECEF; the satellite position must be
/// given in the frame of the reception time (SatelliteState::seen).

#include "common/geodesy.hpp"
#include "common/gps_time.hpp"
#include "ssrz/types.hpp"

namespace osr {

/// Radius of the spherical Earth of the ionosphere models [m].
constexpr double kIonoRadius = 6370e3;
/// Height of the shell for mapping the gridded corrections [m].
constexpr double kGridShellHeight = 400e3;

/// Intersection of the line of sight with a shell.
struct PiercePoint {
  double lat, lon; ///< on the sphere [rad]
  double mapping;  ///< slant / vertical
};

/// \param height        of the shell above the sphere [m]
/// \param receiverRadius distance of the receiver from the Earth centre to use
///                      for the geometry; negative: that of `receiver`
PiercePoint piercePoint(const gnss::Vec3 &receiver, const gnss::Vec3 &satellite,
                        double height, double receiverRadius = -1);

/// Global VTEC: spherical harmonics in a sun fixed frame (ZM006) [TECU].
double globalIonosphere(const ssrz::VtecMeta &meta, const ssrz::Vtec &data,
                        const gnss::Vec3 &receiver, const gnss::Vec3 &satellite,
                        const gnss::GpsTime &t);

/// Ground point of the regional model as an ECEF position.
gnss::Vec3 regionalOrigin(const ssrz::RegIonoMeta &meta);

/// Satellite dependent regional polynomial (ZM005) [TECU].
///
/// The polynomial's origin is where the line from the ground point to the
/// satellite pierced the shell at the start of the update interval; it then
/// moves along with the Sun.
/// \param satelliteAtStart  satellite seen from the ground point at `start`
double regionalIonosphere(const ssrz::RegIonoMeta &meta,
                          const std::vector<double> &coefficients,
                          const gnss::Vec3 &receiver,
                          const gnss::Vec3 &satellite,
                          const gnss::Vec3 &satelliteAtStart,
                          const gnss::GpsTime &t, const gnss::GpsTime &start);

/// Mapping factor for a gridded vertical value (ZM003). Unlike the other stages
/// the receiver is taken to be on the sphere, as the reference converter does.
double gridMapping(const gnss::Vec3 &receiver, const gnss::Vec3 &satellite);

/// Delay of a code observation (and advance of the carrier phase) in metres.
inline double ionosphereMetres(double tecu, double frequency) {
  return 40.3e16 * tecu / (frequency * frequency);
}

} // namespace osr
