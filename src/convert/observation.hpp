#pragma once
/// \file
/// Synthetic observations of a virtual reference station.

#include "convert/datum.hpp"
#include "eph/ephemeris_store.hpp"
#include "osr/antenna.hpp"
#include "osr/correction_store.hpp"

#include <map>
#include <optional>
#include <vector>

namespace convert {

/// One signal of one satellite.
struct SignalObservation {
  int signal;  ///< SSRZ signal bit, see ssrz/signals.hpp
  double code; ///< pseudorange [m]
  /// Carrier phase [cycles]; nothing without a phase bias.
  std::optional<double> phase;
  /// The phase ambiguity differs from the one of the previous epoch (or there
  /// was none): the rover has to start over.
  bool slip = false;
};

struct SatelliteObservation {
  ssrz::SatId sat;
  double elevation; ///< [rad]
  std::vector<SignalObservation> signals;
  int channel = 0; ///< GLONASS frequency channel
};

/// Why satellites that have corrections are missing from an epoch.
struct BuildStats {
  int noCorrections = 0; ///< no complete set of a usable age
  int noEphemeris = 0;   ///< no matching, healthy broadcast ephemeris
  int belowMask = 0;     ///< below the elevation mask
  int noAtmosphere = 0;  ///< not covered by the atmosphere corrections
  /// The satellites left out and why, in words.
  std::vector<std::pair<ssrz::SatId, std::string>> leftOut;
  /// The ones among them that lack only an ionosphere value: orbit, clock and
  /// bias are fine, which is all an output without atmosphere needs.
  std::vector<ssrz::SatId> noIonosphere;
};

struct ObservationOptions {
  /// Satellites below this elevation are left out [rad].
  double elevationMask = 0.05;
  /// Corrections are not used earlier than this after the start of their
  /// interval, even if complete. The reference converter switches about 6 s
  /// into an interval.
  double minAge = 0;
  /// Oldest usable corrections: seconds since the start of their interval.
  double maxAge = 120;
  /// Systems to leave out, bit n = ssrz::Gnss n.
  unsigned excluded = 0;
  /// Satellite antenna patterns; without them no antenna correction is made.
  /// Must outlive the builder.
  const osr::SatelliteAntennas *antennas = nullptr;
};

/// Builds observations epoch by epoch. Keeps what must stay continuous from one
/// epoch to the next: phase ambiguities and wind-up.
class ObservationBuilder {
public:
  ObservationBuilder(const osr::CorrectionStore &corrections,
                     const eph::EphemerisStore &ephemerides,
                     const ObservationOptions &options = {})
      : corrections_(corrections), ephemerides_(ephemerides),
        options_(options) {}

  /// Observations at time t.
  /// \param station  coordinates of the virtual station as they are announced
  ///                 to the rover
  /// \param datum    transformation from the station's frame into the frame of
  ///                 the corrections
  /// \param stats  if given, counts the satellites left out
  std::vector<SatelliteObservation> build(const gnss::GpsTime &t,
                                          const gnss::Vec3 &station,
                                          const DatumTransform &datum,
                                          BuildStats *stats = nullptr);

private:
  struct Ambiguity {
    gnss::GpsTime time; ///< of the last observation
    long cycles = 0;    ///< whole cycles added to the modelled phase
    int slips = 0;      ///< slip counter of the phase bias
  };
  struct Windup {
    gnss::GpsTime time;
    double cycles = 0;
  };

  std::optional<SatelliteObservation> satellite(const ssrz::SatId &sat,
                                                const gnss::GpsTime &t,
                                                const gnss::Vec3 &station,
                                                const gnss::Vec3 &geometry,
                                                BuildStats &stats);

  const osr::CorrectionStore &corrections_;
  const eph::EphemerisStore &ephemerides_;
  ObservationOptions options_;
  std::map<std::pair<ssrz::SatId, int>, Ambiguity> ambiguities_;
  std::map<ssrz::SatId, Windup> windup_;
};

} // namespace convert
