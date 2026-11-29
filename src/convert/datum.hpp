#pragma once
/// \file
/// Transformation between coordinate reference frames.
///
/// The corrections refer to a global frame (ITRF20 for SAPOS), users in Europe
/// want coordinates in the frame fixed to the European plate (ETRF). Between
/// them lies a 15 parameter transformation: a seven parameter similarity
/// transformation whose parameters change linearly with time. The plate moves
/// by about 2.5 cm per year; today the frames differ by almost a metre.

#include "common/geodesy.hpp"
#include "common/gps_time.hpp"

#include <istream>
#include <optional>
#include <string>
#include <vector>

namespace convert {

/// One line of a datum definition file as used by the reference converter:
///
///     FROM=a TO=b T0=year DX= DY= DZ= [cm] RX= RY= RZ= [mas] S= [1e-8]
///     DXDOT= ... SDOT= (the same per year)
struct DatumTransform {
  std::string from, to;
  double epoch = 2000;                   ///< reference year of the parameters
  gnss::Vec3 shift{}, shiftRate{};       ///< [cm], [cm/year]
  gnss::Vec3 rotation{}, rotationRate{}; ///< [mas], [mas/year]
  double scale = 0, scaleRate = 0;       ///< [1e-8], [1e-8/year]

  /// Transform a position from frame `from` to frame `to` at time t.
  gnss::Vec3 apply(const gnss::Vec3 &position, const gnss::GpsTime &t) const;
  /// The transformation in the opposite direction. The parameters are small, so
  /// negating them is exact to well below a millimetre.
  DatumTransform inverse() const;
};

/// All transformations of a definition file. Lines starting with '#' are
/// comments. Throws std::runtime_error for a malformed line.
std::vector<DatumTransform> parseDatumFile(std::istream &in);

/// The transformation from frame `from` to frame `to`, using a definition in
/// either direction. Identity if the names are equal, nothing if undefined.
std::optional<DatumTransform> findDatum(const std::vector<DatumTransform> &all,
                                        const std::string &from,
                                        const std::string &to);

/// Time as a decimal year.
double decimalYear(const gnss::GpsTime &t);

} // namespace convert
