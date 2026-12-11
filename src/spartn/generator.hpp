#pragma once
/// \file
/// SSRZ corrections converted to SPARTN messages.
///
/// The SSRZ side is the one of the RTCM converter: the same stores, the same
/// choice of satellites and corrections. What differs is the form.
///
///  - Orbit, clock and signal biases go out per satellite and constellation
///    (OCB). The signs are those of SPARTN, the opposite of SSRZ: SSRZ values
///    are added to measurements, SPARTN values subtracted.
///  - The atmosphere is not a network but an area: SPARTN has a regular grid
///    with a fixed layout. The generator places a small grid around the rover,
///    evaluates the SSRZ ionosphere (per satellite, slant) and troposphere
///    (zenith) at every node, and sends these values. The receiver
///    interpolates between the nodes. The area follows the rover.
///  - Time tags are in the time scale of the satellite system: GPS time, GPS
///    time minus 14 s for BeiDou, UTC plus 3 hours for GLONASS.
///
/// GPS, GLONASS, Galileo and BeiDou are sent; other satellites are left out.

#include "convert/converter.hpp"
#include "spartn/messages.hpp"

#include <cstdint>
#include <map>
#include <vector>

namespace spartn {

struct GeneratorOptions {
  int solutionId = 1;  ///< 0..127
  int processorId = 0; ///< 0..15
  int siou = 0;        ///< solution issue of update, 0..511
  int areaId = 0;
  int aiou = 0; ///< area issue of update at the start, 0..15
  /// The area is a square of nodes x nodes grid points spaced `spacing`
  /// degrees apart (0.1 steps, up to 3.2). The rover is kept away from its edge
  /// by one spacing; when it gets closer a new area is made.
  int nodes = 5;
  double spacing = 0.2;
  /// Send a plane (slopes per degree) fitted to the nodes, polynomial type 1.
  bool gradient = true;
  /// Send what the plane leaves at every node as a grid.
  bool grid = false;
  /// For tests of the receiver: all orbit, clock and bias values are sent as
  /// zero, the satellites and masks stay as they are.
  bool zero = false;
  /// Send the area definition and the atmosphere; off: orbit, clock, bias only.
  bool atmosphere = true;
  /// For tests of the receiver: leave one part of the atmosphere out.
  bool ionosphere = true, troposphere = true;
  /// For tests of the receiver: send the area definition (gad), the
  /// atmosphere (hpac), or an atmosphere message without content (emptyHpac).
  bool gad = true, hpac = true, emptyHpac = false;
  /// The area and atmosphere messages are stamped this long before the epoch
  /// [s]; 0 gives them the epoch's own time.
  double atmosphereLag = 0;
  /// Atmosphere is sent this often [s].
  double atmosphereInterval = 10;
  /// Expected accuracy as the format codes it (0 = unknown).
  int ionosphereQuality = 5;  ///< 5: 0.28 TECU
  int troposphereQuality = 3; ///< 3: 4 cm
  int leapSeconds = 18;       ///< GPS minus UTC, for the GLONASS time tags
  int ure = 2; ///< 2: 0.02 m; 0 (unknown) makes the X20 drop the corrections
  /// Continuity credited to a satellite and its phase biases when it is first
  /// seen [s]. The service gives no history: what was continuous before the
  /// start is not known, but its biases are kept continuous unless a slip is
  /// flagged. A change of ephemeris or a slip still starts counting at zero.
  double initialContinuity = 0;
  /// 32 bit time tags; off: 16 bit tags, the second of the half day.
  bool fullTimeTag = true;
  /// Minimum time between two new areas [s]; the format allows one change per
  /// 30 s.
  double areaChangeInterval = 30;
};

/// What the last epoch contained.
struct GeneratorStats {
  int satellites[4] = {}; ///< GPS, Galileo, BeiDou, GLONASS in the OCB messages
  bool atmosphere = false;
  size_t bytes = 0;
};

class Generator {
public:
  /// Both stores must outlive the generator.
  Generator(const osr::CorrectionStore &corrections,
            const eph::EphemerisStore &ephemerides,
            const GeneratorOptions &options = {});

  /// The messages for one epoch, as complete frames; empty if nothing can be
  /// said. Call once per epoch, in time order.
  /// \param epoch  the satellites that are usable at the epoch's time
  /// \param rover  the receiver's position, ellipsoidal height
  std::vector<uint8_t> epoch(const convert::Epoch &epoch,
                             const gnss::LatLonHeight &rover);

  const GeneratorStats &stats() const { return stats_; }
  /// The ephemeris issue number (IODE, IODnav, BDS IODC) given to each
  /// satellite of the latest epoch; it must equal the receiver's own.
  std::vector<std::pair<ssrz::SatId, int>> issued() const;
  /// The area in use, nothing before the first epoch.
  const std::optional<Area> &area() const { return area_; }

private:
  /// What is needed of a satellite for this epoch.
  struct Satellite {
    ssrz::SatId sat;
    System system;
    const osr::LowRateEntry *low;
    const osr::HighRateEntry *high;
    const eph::Ephemeris *ephemeris;
    const osr::AtmosphereSet *set;
  };
  /// How long things have been free of jumps, per satellite.
  struct Track {
    gnss::GpsTime seen;    ///< last epoch with corrections
    gnss::GpsTime started; ///< since when the satellite is continuous
    int iode = -1;
    gnss::GpsTime iodeSince;
  };
  struct PhaseTrack {
    int slips = 0;
    int wraps = 0;
    gnss::GpsTime since;
  };

  void placeArea(const gnss::LatLonHeight &rover, const gnss::GpsTime &t);
  /// The OCB message of a constellation; nothing if no satellite qualifies.
  std::optional<Ocb> ocb(const std::vector<Satellite> &sats, System system,
                         const gnss::GpsTime &t);
  bool atmosphere(const std::vector<Satellite> &sats, System system,
                  const gnss::LatLonHeight &rover, const gnss::GpsTime &t,
                  std::vector<uint8_t> &out);
  std::optional<Troposphere> troposphere(const Satellite &any,
                                         const gnss::LatLonHeight &rover,
                                         const gnss::GpsTime &t) const;
  /// Position of node i of the current area.
  gnss::LatLonHeight node(int i, double height) const;
  void emit(int type, System system, const gnss::GpsTime &t,
            const std::vector<uint8_t> &payload, std::vector<uint8_t> &out);

  const osr::CorrectionStore &corrections_;
  const eph::EphemerisStore &ephemerides_;
  GeneratorOptions options_;
  GeneratorStats stats_;
  std::optional<Area> area_;
  int aiou_;
  std::optional<gnss::GpsTime> areaChanged_, atmosphereSent_;
  std::map<ssrz::SatId, Track> tracks_;
  gnss::GpsTime latest_; ///< the epoch of the latest messages
  std::map<std::pair<ssrz::SatId, int>, PhaseTrack> phaseTracks_;
};

} // namespace spartn
