#include "osr/troposphere.hpp"

#include "rtklib.h"

#include <algorithm>
#include <cmath>

extern "C" int gmf_(double *mjd, double *lat, double *lon, double *height,
                    double *zenith, double *hydrostatic, double *wet);

namespace osr {

using gnss::kPi;

namespace {

// The model uses the coarse 10 x 10 degree WGS84 geoid grid with bilinear
// interpolation. Only the nodes around the SAPOS service area are held here;
// the whole metre values were identified from the zenith delays the reference
// converter reports at various positions.
constexpr double kGeoidSouth = 40, kGeoidWest = 0, kGeoidStep = 10;
constexpr double kGeoid[3][3] = {
    // longitude 0, 10, 20 degrees east
    {52, 48, 35}, // latitude 40
    {47, 48, 42}, // latitude 50
    {47, 41, 21}, // latitude 60
};

/// Average and seasonal amplitude of pressure [hPa], temperature [K] and
/// temperature lapse rate [K/m] at latitudes 15, 30, 45, 60 and 75 degrees
/// (Schueler 2001, as listed in the SSRZ specification).
struct Weather {
  double pressure, temperature, lapse;
};
constexpr Weather kAverage[5] = {{1013.25, 299.65, 0.00630},
                                 {1017.25, 294.15, 0.00605},
                                 {1015.75, 283.15, 0.00558},
                                 {1011.75, 272.15, 0.00539},
                                 {1013.00, 263.65, 0.00453}};
constexpr Weather kSeasonal[5] = {{0.00, 0.00, 0.00000},
                                  {-3.75, 7.00, 0.00025},
                                  {-2.25, 11.00, 0.00032},
                                  {-1.75, 15.00, 0.00081},
                                  {-0.50, 14.50, 0.00062}};

/// Day of year including the fraction of the day, 1.0 = start of 1 January.
double dayOfYear(const gnss::GpsTime &t) {
  gtime_t g = gpst2time(t.week(), t.tow());
  return time2doy(g);
}

/// Parameters at sea level for a latitude and day.
Weather weather(double lat, double day) {
  double degrees = std::fabs(gnss::degrees(lat));
  double position = std::clamp((degrees - 15) / 15, 0.0, 4.0);
  int i = std::min(static_cast<int>(position), 3);
  double f = position - i;
  // the minimum of the northern winter is on day 28, south is shifted by half
  // a year
  double phase = lat >= 0 ? 28 : 211;
  double season = std::cos(2 * kPi * (day - phase) / 365.25);
  auto value = [&](double Weather::*m) {
    double average = kAverage[i].*m + f * (kAverage[i + 1].*m - kAverage[i].*m);
    double amplitude =
        kSeasonal[i].*m + f * (kSeasonal[i + 1].*m - kSeasonal[i].*m);
    return average - amplitude * season;
  };
  return {value(&Weather::pressure), value(&Weather::temperature),
          value(&Weather::lapse)};
}

double chebyshev(int n, double x) {
  double a = 1, b = x;
  if (n == 0)
    return a;
  for (int k = 2; k <= n; ++k) {
    double next = 2 * x * b - a;
    a = b;
    b = next;
  }
  return b;
}

} // namespace

double geoidHeight(double lat, double lon) {
  double north = (gnss::degrees(lat) - kGeoidSouth) / kGeoidStep;
  double east = (gnss::degrees(lon) - kGeoidWest) / kGeoidStep;
  if (north >= 0 && north <= 2 && east >= 0 && east <= 2) {
    int i = std::min(static_cast<int>(north), 1);
    int j = std::min(static_cast<int>(east), 1);
    double u = north - i, v = east - j;
    return (1 - u) * ((1 - v) * kGeoid[i][j] + v * kGeoid[i][j + 1]) +
           u * ((1 - v) * kGeoid[i + 1][j] + v * kGeoid[i + 1][j + 1]);
  }
  // elsewhere: RTKLIB's embedded one degree model
  double position[3] = {lat, lon, 0};
  return geoidh(position);
}

ZenithDelay modelZenithDelay(const gnss::LatLonHeight &at,
                             const gnss::GpsTime &t) {
  constexpr double kGravity = 9.80665, kGasConstant = 287.0537625;
  double height = at.height - geoidHeight(at.lat, at.lon);
  Weather w = weather(at.lat, dayOfYear(t));
  double temperature = w.temperature - w.lapse * height;
  double pressure = w.pressure * std::pow(temperature / w.temperature,
                                          kGravity / (kGasConstant * w.lapse));
  // water vapour: saturation pressure at that temperature (Tetens). The
  // humidity table of the specification is not what the reference converter
  // uses.
  double celsius = temperature - 273.15;
  double vapour = 6.1078 * std::exp(17.27 * celsius / (celsius + 237.3));
  double gravity = 1 - 0.00266 * std::cos(2 * at.lat) - 0.00000028 * height;
  return {0.0022768 * pressure / gravity,
          0.0022768 * (1255 / temperature + 0.05) * vapour};
}

Mapping mappingFunction(const gnss::LatLonHeight &at, double elevation,
                        const gnss::GpsTime &t) {
  // modified Julian date of the GPS epoch is 44244
  double mjd = 44244 + (static_cast<double>(t.sec) + t.frac) / 86400;
  double lat = at.lat, lon = at.lon, height = at.height;
  double zenith = kPi / 2 - elevation;
  Mapping m;
  gmf_(&mjd, &lat, &lon, &height, &zenith, &m.dry, &m.wet);
  return m;
}

TropoScales regionalScales(const ssrz::TropoRegionMeta &meta,
                           const ssrz::RegionTropo &data,
                           const gnss::LatLonHeight &at) {
  constexpr double kRadius = 6378135.0;
  double lat0 = gnss::radians(meta.lat), lon0 = gnss::radians(meta.lon);
  // scaled offsets from the ground point
  double x = (at.lat - lat0) * kRadius / meta.horizontalScale;
  double y = (at.lon - lon0) * std::cos(lat0) * kRadius / meta.horizontalScale;
  double z = (at.height - meta.height) / meta.verticalScale;

  TropoScales s{};
  for (int c = ssrz::DRY; c <= ssrz::TOTAL; ++c) {
    const ssrz::TropoCoefDef &def = meta.coef[c];
    size_t i = 0;
    // layout as stored by the decoder: height order, horizontal order, then
    // the position within that order (the latitude order goes up from 0)
    for (int k = 0; k <= def.maxVertical; ++k)
      for (int o = 0; o <= def.maxHorizontal; ++o)
        for (int l = 0; l <= o; ++l, ++i)
          if (i < data.coef[c].size() && !std::isnan(data.coef[c][i]))
            s[c] += data.coef[c][i] * std::pow(z, k) * chebyshev(l, x) *
                    chebyshev(o - l, y);
  }
  return s;
}

} // namespace osr
