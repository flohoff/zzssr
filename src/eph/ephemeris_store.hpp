#pragma once
/// \file
/// Broadcast ephemerides, taken from RTCM3 messages 1019 (GPS), 1020
/// (GLONASS), 1042 (BeiDou) and 1046 (Galileo I/NAV).
///
/// SSR orbit and clock corrections are differences to one particular broadcast
/// ephemeris, named by its issue of data (IOD). Satellites switch to new
/// ephemerides at any time, while corrections for the previous one stay in use
/// for a while, so a history has to be kept per satellite rather than only the
/// newest record.
///
/// Decoding and orbit computation are done by RTKLIB, which is hidden behind
/// this interface.

#include "common/gps_time.hpp"
#include "ssrz/types.hpp"

#include <deque>
#include <map>
#include <memory>

namespace eph {

/// One broadcast ephemeris of one satellite. Cheap to copy.
class Ephemeris {
public:
  struct Data; ///< RTKLIB representation, private to the implementation
  explicit Ephemeris(std::shared_ptr<const Data> data);

  ssrz::SatId sat() const;
  /// Issue of data: 8 bit IODE for GPS, 10 bit IODnav for Galileo, the time
  /// index t_b for GLONASS; for BeiDou a number derived from toe.
  int iod() const;
  /// Reference time of the orbit.
  gnss::GpsTime toe() const;
  /// Reference time of the clock polynomial.
  gnss::GpsTime toc() const;
  /// GLONASS frequency channel (-7..13), 0 for other systems.
  int channel() const;
  /// False if the satellite declares itself unhealthy.
  bool healthy() const;

  /// Satellite state at GPS time t.
  /// \param position  ECEF in the frame of the broadcast orbit [m], antenna
  ///                  phase centre
  /// \param clock     satellite clock offset [s], including the periodic
  ///                  relativistic term of the interface documents but no group
  ///                  delay: signal biases come from the correction stream
  void state(const gnss::GpsTime &t, double position[3], double &clock) const;

private:
  std::shared_ptr<const Data> data_;
};

class EphemerisStore {
public:
  /// Ephemerides kept per satellite.
  static constexpr size_t kHistory = 8;

  EphemerisStore();
  ~EphemerisStore();
  EphemerisStore(const EphemerisStore &) = delete;
  EphemerisStore &operator=(const EphemerisStore &) = delete;

  /// Add the payload of an RTCM3 message.
  /// \param reference  current time to within half a week; the messages carry
  ///                   an ambiguous week number or none at all
  /// \return true if it was a supported ephemeris and is new
  bool add(const std::vector<uint8_t> &payload, const gnss::GpsTime &reference);

  /// The latest ephemeris matching a correction's IOD, or nullptr.
  /// \param ssrIod   IOD from the low rate message
  /// \param iodBits  width of that field; only the lowest iodBits bits of the
  ///                 broadcast IOD are compared (Galileo sends 10 bit IODs)
  const Ephemeris *find(const ssrz::SatId &sat, int ssrIod, int iodBits) const;

  /// The most recently added ephemeris of a satellite, or nullptr.
  const Ephemeris *latest(const ssrz::SatId &sat) const;

  /// Number of ephemerides held for a satellite.
  size_t count(const ssrz::SatId &sat) const;

private:
  struct Decoder;
  std::unique_ptr<Decoder> decoder_;
  /// per satellite, oldest first
  std::map<ssrz::SatId, std::deque<Ephemeris>> history_;
};

} // namespace eph
