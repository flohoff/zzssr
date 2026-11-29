#pragma once
/// \file
/// RTCM 3 output: the station description and the observations.

#include "common/gps_time.hpp"
#include "convert/observation.hpp"

#include <memory>
#include <vector>

namespace rtcm {

/// Produces for each epoch the frames
///   1006 station coordinates, 1008 antenna, 1033 receiver and antenna,
///   1230 GLONASS code-phase biases (all zero), and the observations as MSM4:
///   1074 GPS, 1084 GLONASS, 1094 Galileo, 1124 BeiDou.
/// Encoding is done by RTKLIB.
class Encoder {
public:
  explicit Encoder(int stationId = 1001);
  ~Encoder();
  Encoder(const Encoder &) = delete;
  Encoder &operator=(const Encoder &) = delete;

  /// \param station  ECEF coordinates announced to the rover
  /// \return the concatenated frames; observations are left out entirely if
  ///         there are none
  std::vector<uint8_t>
  encode(const gnss::GpsTime &t, const gnss::Vec3 &station,
         const std::vector<convert::SatelliteObservation> &observations);

private:
  struct State;
  std::unique_ptr<State> state_;
};

} // namespace rtcm
