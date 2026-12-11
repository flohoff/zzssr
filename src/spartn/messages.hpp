#pragma once
/// \file
/// The SPARTN messages the converter writes and their bit level encoding.
///
/// Three kinds are used:
///  - OCB (type 0), per constellation: orbit, clock and signal biases of the
///    satellites, relative to the broadcast ephemeris.
///  - GAD (type 2): rectangular areas with a regular grid of nodes.
///  - HPAC (type 1), per constellation: atmosphere of an area, as a
///    polynomial plus a residual at every grid node. The troposphere is
///    common to all satellites, the ionosphere is given per satellite.
///
/// The structures hold physical values (metres, TECU, degrees). The encoders
/// round them to the resolution of the fields; values outside the range of a
/// field are limited to it, so the caller has to check ranges first where an
/// error would matter (see the *Fits functions).
///
/// Signs follow the SPARTN convention: a correction is *subtracted* from the
/// broadcast value (orbit, clock) or from the raw measurement (biases).
///
/// Only what the converter needs is covered: no yaw angle, no encryption, and
/// polynomials of the lowest order (a single constant per area).

#include <cstdint>
#include <optional>
#include <vector>

namespace spartn {

/// Constellations, numbered as the message subtypes.
enum class System { GPS = 0, GLO = 1, GAL = 2, BDS = 3, QZS = 4 };

// ---------------------------------------------------------------------------
// Orbit, clock, bias
// ---------------------------------------------------------------------------

/// One phase bias of a satellite.
struct PhaseBias {
  /// Index in the system's list of signals (see signalTypes()).
  int type = 0;
  /// The satellite clock this belongs to was estimated with fixed ambiguities.
  bool fixed = true;
  /// How long the bias has been free of jumps: 0..7, see continuityTime().
  int continuity = 0;
  double value = 0; ///< [m]
};

struct CodeBias {
  int type = 0;
  double value = 0; ///< [m]
};

struct OcbSatellite {
  int id = 0;            ///< PRN, starting at 1
  bool doNotUse = false; ///< nothing else is sent for the satellite
  bool orbit = true, clock = true, bias = true; ///< blocks present
  int continuity = 0; ///< of the whole satellite block, 0..7
  int iode = 0;       ///< broadcast ephemeris the corrections belong to
  double radial = 0, along = 0, cross = 0; ///< orbit correction [m]
  int iodeContinuity = 0;       ///< how long the same ephemeris has been in use
  double clockCorrection = 0;   ///< [m]
  int ure = 0;                  ///< expected error, 0 = unknown
  std::vector<PhaseBias> phase; ///< ascending type
  std::vector<CodeBias> code;   ///< ascending type
};

struct Ocb {
  System system = System::GPS;
  int siou = 0;                         ///< solution issue of update, 0..511
  bool endOfSet = false;                ///< last OCB message of the epoch
  bool itrf = true;                     ///< satellite reference datum: ITRF
  int ephemerisType = 0;                ///< 0 = the usual navigation message
  std::vector<OcbSatellite> satellites; ///< ascending id
};

/// The message payload.
std::vector<uint8_t> encode(const Ocb &message);

/// Number of signals that can be named in the bias masks of a system.
int signalTypes(System system);

/// Seconds a continuity indicator 0..7 stands for.
int continuityTime(int indicator);
/// The largest indicator that does not claim more than `seconds`.
int continuityIndicator(double seconds);

/// Whether a clock or orbit value, or a phase bias, can be sent.
bool correctionFits(double metres);
/// Whether a code bias can be sent.
bool codeBiasFits(double metres);

// ---------------------------------------------------------------------------
// Areas
// ---------------------------------------------------------------------------

/// A grid of nodes. The first node is the north west corner; nodes follow
/// west to east, row after row from north to south.
struct Area {
  int id = 0;                         ///< 0..255
  double latitude = 0, longitude = 0; ///< of the first node [deg], 0.1 steps
  int latitudeCount = 1, longitudeCount = 1;            ///< 1..8
  double latitudeSpacing = 0.1, longitudeSpacing = 0.1; ///< [deg], 0.1..3.2
  int nodes() const { return latitudeCount * longitudeCount; }
};

struct Gad {
  int siou = 0;
  int aiou = 0; ///< area issue of update, 0..15
  std::vector<Area> areas;
};

std::vector<uint8_t> encode(const Gad &message);

// ---------------------------------------------------------------------------
// Atmosphere
// ---------------------------------------------------------------------------

/// Troposphere of an area, as zenith delays. The receiver computes
///
///     slant = averageHydrostatic * m_hydrostatic + (constant + residual) *
///     m_wet
///
/// with the mapping functions of its own.
struct Troposphere {
  int quality = 0;                 ///< 0 = unknown, 1..7 get worse
  double averageHydrostatic = 2.3; ///< zenith, at height 0 [m]
  double constant = 0;             ///< polynomial of order 0 [m]
  /// Slope per degree north and east of the area centre [m/deg]; written when
  /// `gradient` is set (polynomial type 1).
  bool gradient = false;
  double gradientLat = 0, gradientLon = 0;
  /// Residual at each node, NaN where not known; empty: no grid.
  std::vector<double> residual;
};

struct IonosphereSatellite {
  int id = 0;
  int quality = 0;     ///< 0 = unknown, 1..15 get worse
  double constant = 0; ///< slant delay, polynomial of order 0 [TECU]
  /// Slope per degree north and east of the area centre [TECU/deg].
  bool gradient = false;
  double gradientLat = 0, gradientLon = 0;
  /// Residual at each node, NaN where not known; empty: no grid.
  std::vector<double> residual;
};

struct HpacArea {
  int id = 0;
  int nodes = 0; ///< grid points of the area
  std::optional<Troposphere> troposphere;
  /// Present with or without satellites; a residual list has `nodes` entries.
  std::optional<std::vector<IonosphereSatellite>> ionosphere;
};

struct Hpac {
  System system = System::GPS;
  int siou = 0;
  int aiou = 0;
  std::vector<HpacArea> areas;
};

std::vector<uint8_t> encode(const Hpac &message);

} // namespace spartn
