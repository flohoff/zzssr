#pragma once
/// \file
/// The one NMEA sentence the converter needs: GGA, the rover's position.

#include "common/geodesy.hpp"
#include "common/gps_time.hpp"

#include <optional>
#include <string>
#include <vector>

namespace io {

/// Content of a GGA sentence.
struct GgaFix {
  double timeOfDay = 0; ///< UTC [s]
  /// Latitude, longitude and *ellipsoidal* height (altitude above the geoid
  /// plus the geoid separation).
  gnss::LatLonHeight position;
  int quality = 0;           ///< 0 = no fix
  int satellites = 0;        ///< satellites used
  double hdop = 0;           ///< 0 if not given
  double correctionAge = -1; ///< age of differential data [s], -1 if not given
};

/// Parse one line, with or without line ending. Nothing unless it is a GGA
/// sentence with a correct checksum and a position.
std::optional<GgaFix> parseGga(const std::string &line);

/// Splits a byte stream, which may mix NMEA with binary data, into NMEA
/// sentences.
class LineSplitter {
public:
  /// \return the complete sentences ('$' up to the line end) now available
  std::vector<std::string> feed(const char *data, size_t size);

private:
  std::string pending_;
};

/// GPS time of a UTC time of day, taking the day that brings it closest to
/// `reference`. \param leapSeconds GPS minus UTC
gnss::GpsTime fromUtcTimeOfDay(double timeOfDay, const gnss::GpsTime &reference,
                               int leapSeconds);

} // namespace io
