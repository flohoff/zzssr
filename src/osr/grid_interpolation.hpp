#pragma once
/// \file
/// Interpolation of gridded atmosphere corrections to the receiver position.
///
/// The format leaves the interpolation to the user. The method here reproduces
/// the reference converter with its default options, determined from its
/// output: only the grid that contains the station nearest to the receiver is
/// used, and a plane is fitted to its stations with weights falling with the
/// third power of the distance.

#include "common/geodesy.hpp"
#include "ssrz/types.hpp"

#include <map>
#include <optional>
#include <vector>

namespace osr {

/// Largest distance to the nearest station at which a grid is still used [m]
/// (reference options -II,ND and -TI,ND).
constexpr double kMaxStationDistance = 500e3;

/// Values of one correction on several grids.
struct GridValues {
  const ssrz::Grid *grid;
  const std::vector<double> *values; ///< per grid point, NaN if invalid
};

/// Why a grid gave no value.
enum class GridFailure {
  None,
  NoStation, ///< no grid station within range
  NoValues,  ///< the nearest grid has nothing for this satellite
  WrongSize, ///< the values do not fit the grid points
  AllInvalid ///< every value of the nearest grid is invalid
};

/// The reason in words.
const char *describe(GridFailure why);

/// Interpolate to `at` (geodetic) on the grid whose station is closest. Nothing
/// if that station is out of range or the grid has no valid value. All grids
/// that could be the closest one should be passed, with or without values.
std::optional<double> interpolate(const std::vector<GridValues> &grids,
                                  const gnss::LatLonHeight &at,
                                  double maxDistance = kMaxStationDistance,
                                  GridFailure *why = nullptr);

} // namespace osr
