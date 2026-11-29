#pragma once
/// \file
/// Satellite antenna phase centre corrections from an ANTEX file.
///
/// A satellite antenna radiates from a slightly different point for every
/// frequency (phase centre offset, PCO) and the phase also depends on the angle
/// to the receiver (phase centre variation, PCV). The orbit corrections refer
/// to the phase centre of the first frequency (L1 / E1).
///
/// How the reference converter applies this was determined from its output:
/// only the carrier phase is corrected, with the offset of the signal's
/// frequency *relative to L1/E1* plus the full variation of the signal's
/// frequency. The pseudorange is left alone.

#include "common/geodesy.hpp"
#include "common/gps_time.hpp"
#include "ssrz/types.hpp"

#include <istream>
#include <map>
#include <string>
#include <vector>

namespace osr {

/// Antenna pattern for one frequency.
struct AntennaFrequency {
  /// Phase centre offset in the satellite body frame [m]; z points to the
  /// Earth.
  gnss::Vec3 offset{};
  std::vector<double> variation; ///< [m] at equally spaced nadir angles
};

/// One antenna of one satellite, valid for a period of time (a PRN is reused by
/// later satellites).
struct SatelliteAntenna {
  gnss::GpsTime from, until;
  double firstAngle = 0, angleStep = 1; ///< nadir angles of `variation` [deg]
  std::map<int, AntennaFrequency> frequencies; ///< by RINEX band digit
};

class SatelliteAntennas {
public:
  /// Read the satellite entries of an ANTEX file; receiver antennas are
  /// skipped. Throws std::runtime_error if there is none.
  void read(std::istream &in);

  /// Correction to add to a modelled carrier phase [m].
  /// \param band     RINEX band digit of the signal, e.g. 5 for "5Q"
  /// \param toReceiver  unit vector from the satellite to the receiver
  /// \param axes     satellite body axes x, y, z in the same frame
  /// \return 0 if the satellite or frequency is not in the file
  double phaseCorrection(const ssrz::SatId &sat, int band,
                         const gnss::Vec3 &toReceiver,
                         const gnss::Vec3 (&axes)[3],
                         const gnss::GpsTime &t) const;

  /// The antenna of a satellite at time t, or nullptr.
  const SatelliteAntenna *find(const ssrz::SatId &sat,
                               const gnss::GpsTime &t) const;

  size_t size() const;

private:
  std::map<ssrz::SatId, std::vector<SatelliteAntenna>> antennas_;
};

} // namespace osr
