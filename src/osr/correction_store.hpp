#pragma once
/// \file
/// Time ordered satellite corrections.
///
/// The decoder delivers independent messages with 15 minute time tags. This
/// store gives them absolute times, keeps a short history, connects high rate
/// to low rate corrections and makes phase biases continuous.

#include "common/geodesy.hpp"
#include "common/gps_time.hpp"
#include "osr/grid_interpolation.hpp"
#include "ssrz/decoder.hpp"

#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>

namespace osr {

/// A phase bias made continuous over time.
struct ContinuousPhaseBias {
  int signal;
  double cycles; ///< transmitted value plus a whole number of cycle ranges
  /// Increases whenever continuity is lost. An ambiguity that includes this
  /// bias must be considered new when the number changes.
  int slips;
};

/// Low rate corrections of one satellite.
struct LowRateEntry {
  gnss::GpsTime time; ///< start of the update interval, from the time tag
  int interval;       ///< length of the update interval [s]
  ssrz::SatLowRate data;
  int iodBits; ///< width of data.iod
  std::vector<ContinuousPhaseBias> phase;
};

/// High rate corrections of one satellite.
struct HighRateEntry {
  gnss::GpsTime time;
  ssrz::SatHighRate data;
};

/// Gridded values belonging to one grid.
struct GridData {
  /// The definition that was valid when the values arrived.
  std::shared_ptr<const ssrz::Grid> grid;
  std::map<ssrz::SatId, std::vector<double>> iono; ///< vertical TECU
  std::map<int, std::vector<double>> tropo; ///< component -> scale factor
};

/// The atmospheric corrections of one update interval. It fills up while the
/// messages of the interval arrive.
struct AtmosphereSet {
  gnss::GpsTime time; ///< start of the interval
  /// Metadata as of the latest message of the set.
  ssrz::Metadata metadata;
  std::optional<ssrz::Vtec> vtec;
  std::map<ssrz::SatId, std::vector<double>> regionalIono; ///< coefficients
  std::map<int, GridData> grids;                           ///< by grid ID
  std::optional<ssrz::RegTropo> regionalTropo;
};

/// Returns the current definition of a grid, or nullptr.
using GridLookup = std::function<const ssrz::Grid *(int id)>;

class CorrectionStore {
public:
  /// Default history length in seconds.
  static constexpr double kHistory = 300;
  /// \param history  how long corrections are kept [s]; analysing a recording
  ///                 after reading it completely needs more than live use
  explicit CorrectionStore(double history = kHistory) : history_(history) {}
  /// Largest change of a phase bias that is still taken as continuous when the
  /// discontinuity counter announced an event [cycles].
  static constexpr double kMaxPhaseStep = 0.25;
  /// A satellite that was absent for longer than this starts over [s].
  static constexpr double kMaxPhaseGap = 120;

  /// Take over a decoded message. Time tags and corrections are of interest,
  /// everything else is ignored.
  /// \param metadata  the decoder's metadata at the time of the message
  /// \param grids     needed for gridded corrections, which are dropped
  ///                  without it
  void add(const ssrz::Message &message, const ssrz::Metadata &metadata,
           const GridLookup &grids = {});

  /// Set the time used to resolve time tags. The stream's own time tag message
  /// (ZM009) does this too; until either happened corrections are dropped.
  void setReference(const gnss::GpsTime &t) { reference_ = t; }
  const std::optional<gnss::GpsTime> &reference() const { return reference_; }

  /// The newest low rate corrections usable at time t: not from the future and
  /// at most maxAge seconds past the start of their interval. nullptr if none.
  const LowRateEntry *lowRate(const ssrz::SatId &sat, const gnss::GpsTime &t,
                              double maxAge = 120) const;

  /// The newest high rate correction at time t that belongs to `low`, i.e. lies
  /// in its update interval. High rate values refine one particular low rate
  /// set and must not be combined with another one.
  const HighRateEntry *highRate(const LowRateEntry &low,
                                const gnss::GpsTime &t) const;

  /// The atmosphere of the interval starting at `start` (a LowRateEntry::time),
  /// or nullptr.
  const AtmosphereSet *atmosphere(const gnss::GpsTime &start) const;

  /// Whether every part of the interval's atmosphere that the satellite needs
  /// at the position has arrived: global and regional ionosphere, regional
  /// troposphere, and the gridded values of the grid nearest to the position.
  /// \param why  if given, the reason when the grid values are unusable
  bool complete(const AtmosphereSet &set, const ssrz::SatId &sat,
                const gnss::LatLonHeight &at, GridFailure *why = nullptr) const;

  /// The corrections to use for a satellite at time t: the newest low rate set
  /// of which every part has arrived, within the age limits [s]. Mixing an
  /// interval that is still being received with older atmosphere would make
  /// jumps.
  struct Usable {
    const LowRateEntry *low = nullptr;
    const AtmosphereSet *atmosphere = nullptr;
    /// Without a result: why the newest set was skipped, if it was for its
    /// grid values.
    GridFailure skipped = GridFailure::None;
  };
  Usable usable(const ssrz::SatId &sat, const gnss::GpsTime &t,
                const gnss::LatLonHeight &at, double minAge,
                double maxAge) const;

  /// All satellites that have low rate corrections.
  std::vector<ssrz::SatId> satellites() const;

  /// All entries of a satellite, oldest first.
  const std::deque<LowRateEntry> &lowRates(const ssrz::SatId &sat) const;
  const std::deque<HighRateEntry> &highRates(const ssrz::SatId &sat) const;

private:
  struct PhaseState {
    gnss::GpsTime time;
    double cycles = 0;
    int discontinuity = 0;
    int slips = 0;
  };

  void addLowRate(const ssrz::LowRate &m, const ssrz::LowRateMeta &meta);
  void addHighRate(const ssrz::HighRate &m);
  /// Drop satellites without a correction for longer than the history.
  void forgetGone(const gnss::GpsTime &now);
  /// The set of the interval with time tag `tag`, created if necessary.
  AtmosphereSet &atmosphereAt(int tag, const ssrz::Metadata &metadata);
  ContinuousPhaseBias continuous(const ssrz::SatId &sat,
                                 const ssrz::PhaseBias &bias, double range,
                                 const gnss::GpsTime &t);

  double history_;
  std::optional<gnss::GpsTime> reference_;
  std::map<ssrz::SatId, std::deque<LowRateEntry>> low_;
  std::map<ssrz::SatId, std::deque<HighRateEntry>> high_;
  std::map<std::pair<ssrz::SatId, int>, PhaseState> phase_; ///< by signal
  std::deque<AtmosphereSet> atmosphere_;                    ///< oldest first
  /// Grid definitions shared between the sets that use them.
  std::map<int, std::shared_ptr<const ssrz::Grid>> grids_;
};

} // namespace osr
