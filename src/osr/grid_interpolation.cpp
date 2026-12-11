#include "osr/grid_interpolation.hpp"

#include <algorithm>
#include <cmath>

namespace osr {

namespace {

constexpr double kMeanRadius = 6371e3;

/// Horizontal distance in a flat approximation around `at` [m].
double distance(const ssrz::GridPoint &p, const gnss::LatLonHeight &at) {
  double north = (p.lat - at.lat) * kMeanRadius;
  double east = (p.lon - at.lon) * kMeanRadius * std::cos(at.lat);
  return std::hypot(north, east);
}

/// Weighted least squares fit of a + b * dlat + c * dlon, returning a, the
/// value at the receiver. Falls back to the weighted mean if the stations do
/// not span a plane.
double fit(const GridValues &g, const gnss::LatLonHeight &at) {
  double n[3][4] = {}; // normal equations and right hand side
  size_t index = 0, used = 0;
  for (const ssrz::Chain &chain : g.grid->chains) {
    for (const ssrz::GridPoint &p : chain.points) {
      double value = (*g.values)[index++];
      if (std::isnan(value))
        continue;
      double d = distance(p, at);
      if (d < 1) // on a station: its value, the weight would be unbounded
        return value;
      double km = d / 1000;
      double w = 1 / (km * km * km);
      double row[3] = {1, p.lat - at.lat, p.lon - at.lon};
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c)
          n[r][c] += w * row[r] * row[c];
        n[r][3] += w * row[r] * value;
      }
      ++used;
    }
  }
  double mean = n[0][3] / n[0][0];
  if (used < 3)
    return mean;
  // Gauss-Jordan elimination; a vanishing pivot means collinear stations
  double scale[3] = {n[0][0], n[1][1], n[2][2]};
  for (int i = 0; i < 3; ++i) {
    if (!(std::fabs(n[i][i]) > 1e-9 * scale[i]))
      return mean;
    for (int r = 0; r < 3; ++r) {
      if (r == i)
        continue;
      double factor = n[r][i] / n[i][i];
      for (int c = 0; c < 4; ++c)
        n[r][c] -= factor * n[i][c];
    }
  }
  return n[0][3] / n[0][0];
}

} // namespace

const char *describe(GridFailure why) {
  switch (why) {
  case GridFailure::NoStation:
    return "no grid station in range";
  case GridFailure::NoValues:
    return "the nearest grid has no values for the satellite";
  case GridFailure::WrongSize:
    return "the grid values do not fit the grid points";
  case GridFailure::AllInvalid:
    return "all values of the nearest grid are invalid";
  default:
    return "";
  }
}

std::optional<double> interpolate(const std::vector<GridValues> &grids,
                                  const gnss::LatLonHeight &at,
                                  double maxDistance, GridFailure *why) {
  GridFailure none;
  GridFailure &reason = why ? *why : none;
  reason = GridFailure::None;
  // The grid is chosen by its geometry alone. If it has no value for this
  // satellite, values from farther away are not borrowed.
  const GridValues *best = nullptr;
  double nearest = maxDistance;
  for (const GridValues &g : grids) {
    if (!g.grid)
      continue;
    for (const ssrz::Chain &chain : g.grid->chains) {
      for (const ssrz::GridPoint &p : chain.points) {
        double d = distance(p, at);
        if (d <= nearest) {
          nearest = d;
          best = &g;
        }
      }
    }
  }
  if (!best) {
    reason = GridFailure::NoStation;
    return std::nullopt;
  }
  if (!best->values) {
    reason = GridFailure::NoValues;
    return std::nullopt;
  }
  if (best->values->size() != best->grid->numPoints()) {
    reason = GridFailure::WrongSize;
    return std::nullopt;
  }
  for (double v : *best->values)
    if (!std::isnan(v))
      return fit(*best, at);
  reason = GridFailure::AllInvalid;
  return std::nullopt;
}

} // namespace osr
