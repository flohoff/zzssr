#pragma once
/// \file
/// Slant tropospheric delay: an a priori model scaled by SSRZ corrections.
///
///     delay = STDdry * (1 + s_dry) + STDwet * (1 + s_wet)
///             + (STDdry + STDwet) * s_total
///
/// STD are the slant delays of the model, i.e. zenith delays times the Global
/// Mapping Function. The scale factors s come from the regional polynomials
/// (ZM007) and the gridded values (ZM004). The model has to be the one the
/// service provider used to estimate them.
///
/// The "mapping function improvement" parameters of ZM007 are decoded but not
/// applied: the reference converter does not apply those SAPOS sends.

#include "common/geodesy.hpp"
#include "common/gps_time.hpp"
#include "ssrz/types.hpp"

#include <array>

namespace osr {

/// Geoid undulation (height of the geoid above the WGS84 ellipsoid) [m].
double geoidHeight(double lat, double lon);

struct ZenithDelay {
  double dry = 0, wet = 0; ///< [m]
};

/// A priori zenith delays from Saastamoinen's formulas with standard
/// meteorological parameters for latitude and day of year.
ZenithDelay modelZenithDelay(const gnss::LatLonHeight &at,
                             const gnss::GpsTime &t);

/// Global Mapping Function factors for an elevation [rad].
struct Mapping {
  double dry = 1, wet = 1;
};
Mapping mappingFunction(const gnss::LatLonHeight &at, double elevation,
                        const gnss::GpsTime &t);

/// Scale factors per component, indexed by ssrz::DRY, WET, TOTAL.
using TropoScales = std::array<double, 3>;

/// Evaluate the polynomials of one region at a position.
TropoScales regionalScales(const ssrz::TropoRegionMeta &meta,
                           const ssrz::RegionTropo &data,
                           const gnss::LatLonHeight &at);

} // namespace osr
