#pragma once
#include "ssrz/types.hpp"

#include <string>
#include <variant>

namespace ssrz {

/// A decoded message; std::monostate if decoding did not succeed.
using Message =
    std::variant<std::monostate, HighRate, LowRate, GridIono, GridTropo,
                 RegIono, Vtec, RegTropo, TimeTag, StreamId, LeapSecond,
                 GroupsUpdate, MetadataUpdate, GridUpdate>;

/// Outcome of decoding one message.
struct Result {
  enum Status {
    OK,
    /// Not an error: something this message depends on (metadata, grid,
    /// satellite groups or a previous low rate message) has not arrived yet.
    /// Normal for the first half minute after joining a stream.
    PENDING,
    /// Corrupt data or a format variant this decoder does not implement.
    ERROR
  };
  int number = 0; ///< SSRZ message number x of ZM00x, 0 if unknown
  Status status = ERROR;
  std::string error; ///< reason if status is not OK
  Message message;
};

/// Stateful decoder for one SSRZ stream.
///
/// SSRZ messages depend on each other, so one decoder instance must see all
/// messages of exactly one stream, in order:
///
///     ZM011 satellite groups ─┐
///     ZM012 metadata ─────────┼─> ZM002 low rate ─> ZM001, ZM003, ZM005
///     ZM013 grids ────────────┴─> ZM003, ZM004
///
/// ZM001, ZM003 and ZM005 do not say which satellites they contain. That list
/// is derived from the satellite groups they name, restricted to the
/// satellites of the low rate messages *of the same update interval*. If one of
/// those was lost on the air the list is unknown: a list from an earlier
/// interval may well have the right length but different satellites, and values
/// would silently be assigned to the wrong ones. Such messages are reported as
/// PENDING instead.
///
/// The format has no per message length or version information beyond the RTCM
/// frame, so a message is accepted only if decoding consumes it exactly, up to
/// zero padding. This catches wrong metadata and misinterpreted fields.
class Decoder {
public:
  /// Decode one RTCM3 payload containing message 4090 sub type 7.
  /// A message that fails or is pending does not change the decoder state.
  Result decode(const std::vector<uint8_t> &payload);

  /// Current satellite groups, or nullptr.
  const SatGroups *groups() const { return groups_ ? &*groups_ : nullptr; }
  /// Metadata received so far.
  const Metadata &metadata() const { return meta_; }
  /// Grid definition by ID, or nullptr.
  const Grid *grid(int id) const {
    auto it = grids_.find(id);
    return it == grids_.end() ? nullptr : &it->second;
  }

private:
  std::optional<SatGroups> groups_;
  Metadata meta_;
  std::map<int, Grid> grids_; ///< by grid ID, latest IOD only
  /// What the latest low rate message said about a satellite of its groups.
  struct LowRateState {
    int time;     ///< time tag of that message
    int interval; ///< its update interval in seconds, at least 1
    bool present; ///< whether the message carried the satellite
  };
  /// Entries exist for every satellite of every low rate group received so far.
  /// A low rate message replaces the entries of the groups it names and leaves
  /// others untouched.
  std::map<SatId, LowRateState> lowRate_;

  friend class Parser;
};

} // namespace ssrz
