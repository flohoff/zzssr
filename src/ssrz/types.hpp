#pragma once
/// \file
/// Data structures produced by the SSRZ decoder.
///
/// SSRZ is a State Space Representation (SSR) format: instead of observations
/// of a reference station it transports the individual GNSS error sources, from
/// which a client computes observations for any position.
///
/// The stream carries two kinds of data:
///  - **Metadata** (satellite groups, grids, bin sizes, resolutions, model
///    parameters). It changes rarely and is required to decode anything else,
///    because the correction messages are not self describing.
///  - **Corrections** (clock, orbit, signal biases, ionosphere, troposphere),
///    updated every few seconds.
///
/// All values here are already scaled to physical units. A value that the
/// stream marks as invalid is stored as NaN.
///
/// Field numbers such as ZDF070 or block names such as ZMB002 refer to the
/// SSRZ specification.

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <tuple>
#include <vector>

namespace ssrz {

/// GNSS index: the SSRZ GNSS ID minus one, which is also the bit number in the
/// GNSS bit masks.
enum Gnss {
  GPS,
  GLO, ///< GLONASS
  GAL, ///< Galileo
  QZS, ///< QZSS
  SBS, ///< SBAS
  BDS, ///< BeiDou
  IRN  ///< IRNSS / NavIC
};
/// Width of the GNSS bit masks; indices above IRN are reserved.
constexpr int kNumGnss = 16;

/// A satellite.
struct SatId {
  int sys; ///< Gnss index
  /// SSRZ satellite ID, starting at 1: the PRN for GPS and BeiDou, the slot
  /// number for GLONASS, PRN - 192 for QZSS, PRN - 119 for SBAS.
  int id;
  /// Ordering by system, then ID. This is the order in which satellites appear
  /// inside the messages, so sorted containers can be used directly.
  bool operator<(const SatId &o) const {
    return std::tie(sys, id) < std::tie(o.sys, o.id);
  }
  bool operator==(const SatId &o) const { return sys == o.sys && id == o.id; }
};

/// One 32 bit signal mask per GNSS. Bit n stands for the n-th signal of that
/// system's signal table (see signals.hpp).
using SignalMask = std::array<uint32_t, kNumGnss>;

/// Troposphere components; the value is the bit number in the component mask.
enum TropoComponent {
  DRY,
  WET,
  TOTAL,  ///< dry and wet combined
  MAPPING ///< improvement of the elevation mapping function
};

// ---------------------------------------------------------------------------
// Metadata
// ---------------------------------------------------------------------------

/// Nominal update behaviour of a correction.
struct Timing {
  int interval = 0; ///< update interval in seconds (also its validity)
  int offset = 0;   ///< offset of the update interval in seconds
  /// Satellite groups (or regions) this timing applies to, bit 0 = first one.
  /// 0 if the timing is not tied to groups.
  uint32_t groups = 0;
};

/// Parameter block of an atmosphere model (ZDB060). The meaning of the numbers
/// depends on the correction the block belongs to.
struct ModelParams {
  int id = 0;
  int version = 0;
  std::vector<int32_t> ints;
  std::vector<float> floats;
};

/// How satellite parameters are bundled into one Rice block (ZDB021).
///
/// Rice coding compresses best when values of similar magnitude share a bin
/// size, so a service may split satellites by GNSS into several blocks.
struct SatRiceDef {
  uint16_t systems = 0; ///< GNSS mask: whose satellites are in this block
  std::vector<int> p0;  ///< default bin size parameter, one per component
};

/// How signal biases are bundled into one Rice block (ZDB022).
struct SignalRiceDef {
  SignalMask signals{}; ///< signals contained in this block
  int p0 = 0;           ///< default bin size parameter
};

/// How model coefficients are bundled into one Rice block (ZDB024, ZDB028).
///
/// The mask selects either polynomial orders (bit n = total order l+m = n) or
/// entries of a parameter list (bit n = parameter n).
struct MaskRiceDef {
  std::vector<bool> mask;
  int p0 = 0; ///< default bin size parameter
};

/// Description of a satellite dependent parameter such as clock or orbit.
/// The number of components is resolution.size().
struct SatParam {
  /// Value of one integer step per component, before the per block scale
  /// factor 2^a is applied.
  std::vector<double> resolution;
  std::vector<SatRiceDef> blocks; ///< in transmission order
};

/// Which satellites belong to which satellite group (ZMB011).
///
/// Messages do not list their satellites. They name groups by a bit mask, and
/// the satellite list follows from these definitions. Low rate and high rate
/// messages have separate sets of groups. Within a group the satellites are
/// sorted.
struct SatGroups {
  std::vector<std::vector<SatId>> lowRate, highRate;
};

/// Metadata of the high rate message ZM001 (ZMB001).
struct HighRateMeta {
  std::vector<Timing> timing;
  SatParam clock; ///< one component [m]
  SatParam orbit; ///< zero or one component: radial [m]
};

/// Metadata of the low rate message ZM002 (ZMB002).
struct LowRateMeta {
  std::vector<Timing> timing;
  /// Width of the broadcast ephemeris issue-of-data field per GNSS.
  std::array<int, kNumGnss> iodBits{};
  SatParam clock;            ///< C0 [m] and optionally C1 [m/s]
  SatParam orbit;            ///< radial, along track, cross track [m]
  SatParam velocity;         ///< zero or three components [m/s]
  double codeResolution = 0; ///< code bias step [m]
  std::vector<SignalRiceDef> codeBlocks;
  /// At most one signal per GNSS whose code bias is zero by definition (it is
  /// absorbed into the clock) and therefore not transmitted.
  SignalMask codeReference{};
  SignalMask phaseSignals{}; ///< signals with a phase bias
  /// Phase biases are unsigned fractions of a cycle range: one integer step is
  /// phaseRange / 2^phaseBits cycles.
  int phaseRange = 0, phaseBits = 0;
  int phaseOverflowBits = 0; ///< maximum of the discontinuity indicator
};

/// Metadata of the gridded ionosphere message ZM003 (ZMB003).
struct GridIonoMeta {
  std::vector<Timing> timing;
  double resolution = 0; ///< TECU
  int p0 = 0;            ///< default bin size of all blocks in ZM003
};

/// Metadata of the gridded troposphere message ZM004 (ZMB004).
struct GridTropoMeta {
  Timing timing;
  ModelParams model;
  unsigned components = 0;            ///< mask, bit = TropoComponent
  std::array<double, 3> resolution{}; ///< scale factor step per component
  std::array<int, 3> p0{};            ///< default bin size per component
};

/// Metadata of the satellite dependent regional ionosphere ZM005 (ZMB005).
struct RegIonoMeta {
  std::vector<Timing> timing;
  /// ints[0] = number of polynomial coefficients per satellite;
  /// floats = layer height [km], ground point latitude [deg], longitude [deg],
  /// height [m].
  ModelParams model;
  double resolution = 0;           ///< TECU
  std::vector<MaskRiceDef> blocks; ///< masks select polynomial orders
};

/// Metadata of the global VTEC ionosphere ZM006 (ZMB006).
struct VtecMeta {
  Timing timing;
  /// ints[0] = number of coefficients, ints[1] = layers, ints[2] = degree,
  /// ints[3] = order; floats[1] = layer height [km].
  ModelParams model;
  int encoder = 0;       ///< 1 = Rice coding
  double resolution = 0; ///< TECU
};

/// Polynomial layout of one troposphere component (ZDB050).
struct TropoCoefDef {
  int maxHorizontal = 0;           ///< highest total horizontal order l+m
  int maxVertical = 0;             ///< highest order k in height
  double resolution = 0;           ///< scale factor step
  std::vector<MaskRiceDef> blocks; ///< masks select horizontal orders
  /// True: the blocks repeat once per height order k. False: each block holds
  /// the coefficients of all height orders.
  bool separateHeights = false;
};

/// Metadata of one troposphere region (ZMB007).
struct TropoRegionMeta {
  int id = 0; ///< region ID, starting at 1
  /// Ground point origin: reference point of the polynomials [deg, deg, m].
  double lat = 0, lon = 0, height = 0;
  double horizontalScale = 0;       ///< normalises horizontal distances [m]
  double verticalScale = 0;         ///< normalises height differences [m]
  unsigned components = 0;          ///< mask, bit = TropoComponent
  std::array<TropoCoefDef, 3> coef; ///< indexed by DRY, WET, TOTAL
  // mapping function improvement, present if bit MAPPING is set
  int mappingHorizontal = 0, mappingVertical = 0;
  int mappingMaxElevation = 0; ///< apply only below this elevation [deg]
  double mappingResolution = 0;
  std::vector<MaskRiceDef> mappingBlocks; ///< masks select parameters
};

struct RegTropoMeta {
  std::vector<Timing> timing; ///< Timing::groups selects regions here
  std::vector<TropoRegionMeta> regions;
};

/// All metadata blocks sharing one metadata issue of data (IOD). A block that
/// has not been received yet is empty.
struct Metadata {
  int iod = -1; ///< -1 until the first ZM012
  std::optional<HighRateMeta> highRate;
  std::optional<LowRateMeta> lowRate;
  std::optional<GridIonoMeta> gridIono;
  std::optional<GridTropoMeta> gridTropo;
  std::optional<RegIonoMeta> regIono;
  std::optional<VtecMeta> vtec;
  std::optional<RegTropoMeta> regTropo;
};

/// A point of a correction grid, normally a reference station of the network.
struct GridPoint {
  double lat = 0, lon = 0; ///< radians
  double height = 0;       ///< metres, only if Grid::hasHeight
};

/// A run of grid points that is encoded as a strip of triangles. The order of
/// the points is the order of the values in the gridded messages.
struct Chain {
  std::vector<GridPoint> points;
  /// For points 3, 4, ... the indices (a, b, c) of three earlier points of the
  /// chain, used to predict a gridded value as x[a] + x[b] - x[c]. Empty if
  /// the grid does not support the predictor.
  std::vector<std::array<int, 3>> predictors;
};

/// Grid definition (ZM013). The IOD links gridded corrections to the exact
/// version of the grid they were computed for.
struct Grid {
  int id = 0, iod = 0;
  bool hasHeight = false;
  std::vector<Chain> chains;
  /// Total number of points over all chains.
  size_t numPoints() const {
    size_t n = 0;
    for (const auto &c : chains)
      n += c.points.size();
    return n;
  }
};

// ---------------------------------------------------------------------------
// Messages
//
// `time` is the time tag of a correction message: whole seconds since the start
// of the current 15 minute interval of GPS time (0..899). The full GPS time has
// to be recovered from ZM009 or the receiver clock.
// ---------------------------------------------------------------------------

struct SatHighRate {
  SatId sat;
  std::vector<double> clock; ///< correction added to the low rate clock [m]
  std::vector<double> orbit; ///< radial [m], empty if not transmitted
};

/// ZM001, high rate clock (and radial orbit) corrections.
struct HighRate {
  int time = 0;
  std::vector<SatHighRate> sats;
};

struct CodeBias {
  int signal;   ///< bit number in the signal mask
  double value; ///< metres
};

struct PhaseBias {
  int signal;
  double value; ///< cycles, in [0, phase range)
  /// Overflow/discontinuity indicator: tells how recently the last cycle slip
  /// or cycle overflow of this bias happened. 0 means "not for a long time";
  /// the maximum means "just now", and the value counts down by one each time
  /// the elapsed time doubles.
  int discontinuity;
};

struct SatLowRate {
  SatId sat;
  /// Issue of data of the broadcast ephemeris the orbit and clock corrections
  /// refer to. They are only valid together with exactly that ephemeris.
  int iod = 0;
  std::vector<double> clock;    ///< C0 [m], optionally C1 [m/s]
  std::vector<double> orbit;    ///< radial, along track, cross track [m]
  std::vector<double> velocity; ///< same axes [m/s], often empty
  std::vector<CodeBias> code;   ///< by signal; includes the reference signal
  std::vector<PhaseBias> phase; ///< by signal; only the valid ones
};

/// ZM002, the satellite corrections.
struct LowRate {
  int iod = 0;           ///< metadata IOD needed to decode this message
  bool announce = false; ///< new metadata is about to take effect
  int time = 0;
  std::vector<SatLowRate> sats;
};

/// A list of numbers belonging to one satellite.
struct SatValues {
  SatId sat;
  std::vector<double> values;
};

/// ZM003, residual ionosphere on a grid.
struct GridIono {
  int time = 0, gridId = 0, gridIod = 0;
  /// Vertically mapped TEC [TECU], one value per grid point in grid order
  /// (chain after chain).
  std::vector<SatValues> sats;
};

/// ZM004, residual troposphere on a grid.
struct GridTropo {
  int time = 0, gridId = 0, gridIod = 0;
  /// TropoComponent -> scale factor per grid point in grid order.
  std::map<int, std::vector<double>> components;
};

/// ZM005, satellite dependent ionosphere polynomials of the region.
struct RegIono {
  int time = 0;
  /// Coefficients [TECU] in the order a00, a01, a10, a11, a02, a20, truncated
  /// to the number the model uses.
  std::vector<SatValues> sats;
};

/// ZM006, global vertical TEC model.
struct Vtec {
  int time = 0;
  std::vector<double> coef; ///< TECU; empty if the message flags no data
};

struct RegionTropo {
  int id = 0;
  /// Per component (DRY, WET, TOTAL), empty if not transmitted. The
  /// coefficient of height order k, total horizontal order o and position j
  /// within that order is at index k * H + o * (o + 1) / 2 + j, where H is the
  /// number of horizontal coefficients.
  std::array<std::vector<double>, 3> coef;
  std::vector<double> mapping; ///< mapping function improvements
};

/// ZM007, regional troposphere polynomials.
struct RegTropo {
  int time = 0;
  std::vector<RegionTropo> regions;
};

/// ZM009, absolute time reference.
struct TimeTag {
  int type = 0;    ///< 0..6, defines resolution and range of `seconds`
  int week = -1;   ///< GPS week, -1 if the type does not carry it
  int seconds = 0; ///< for type 6 the GPS time of week
};

/// ZM010, who sends the stream.
struct StreamId {
  int version = 0;
  int provider = 0; ///< e.g. 33 = BKG, 34 = SAPOS ZSS
  int stream = 0;
};

/// ZM024, announced leap second.
struct LeapSecond {
  int year = 0, month = 0;   ///< when the next change applies
  int current = 0;           ///< GPS - UTC [s] valid until then
  std::optional<int> change; ///< -1, 0, +1; empty = withdraw announcement
};

// Metadata messages only update the decoder state; these mark which part.
struct GroupsUpdate {};
struct MetadataUpdate {};
struct GridUpdate {
  std::vector<int> ids;
};

} // namespace ssrz
