#pragma once
/// \file
/// The observable state of the engine: a plain copy of everything an observer
/// may want to show, from a row of LEDs to a diagnostic screen.
///
/// All ages are seconds since the event, measured with the clock the
/// application passes into the engine; -1 means "never".

#include "lib/receiver_settings.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace zzssr {

/// A byte stream into the engine.
struct InputState {
  bool alive = false; ///< data arrived recently
  double age = -1;    ///< of the last data
  uint64_t bytes = 0;
  /// DAB: RTCM frames with a valid checksum. Receiver: GGA sentences.
  uint64_t frames = 0;
  /// DAB only: rejected frame candidates (bad checksum).
  uint64_t errors = 0;
};

/// One kind of SSR correction.
struct PartState {
  bool expected = false; ///< the service's metadata announces it
  bool current = false;  ///< received recently enough to be used
  double age = -1;       ///< of the last decoded message
};

/// What is known of the correction stream.
struct SsrState {
  bool timeKnown = false;       ///< a full time tag has been received
  bool metadata = false;        ///< needed to decode the corrections
  bool satelliteGroups = false; ///< which satellites the messages contain
  int grids = 0;                ///< grid definitions received

  PartState highRate;      ///< satellite clocks
  PartState lowRate;       ///< orbits, clocks and biases
  PartState globalIono;    ///< global ionosphere model
  PartState regionalIono;  ///< ionosphere per satellite
  PartState griddedIono;   ///< ionosphere residuals on grid points
  PartState regionalTropo; ///< troposphere model
  PartState griddedTropo;  ///< troposphere residuals on grid points

  uint64_t messages = 0; ///< SSRZ messages decoded
  uint64_t pending = 0;  ///< could not be decoded yet (normal after start)
  uint64_t errors = 0;   ///< could not be decoded at all

  /// Everything needed has arrived and everything announced is current.
  bool complete = false;
};

/// Satellites of one GNSS.
struct SystemState {
  int corrected = 0;     ///< with current orbit and clock corrections
  int withEphemeris = 0; ///< of these, with the matching broadcast ephemeris
  int sent = 0;          ///< in the last correction epoch
};

/// The receiver's own position report, from its latest GGA sentence.
struct RoverState {
  bool known = false; ///< a position was reported recently
  double age = -1;
  /// GGA quality: 0 none, 1 autonomous, 2 differential, 4 RTK fixed, 5 RTK
  /// float; 0 whenever the position is not current.
  int quality = 0;
  double latitude = 0, longitude = 0; ///< [deg]
  double height = 0;                  ///< above the ellipsoid [m]
  double utc = 0;                     ///< seconds of the UTC day
  int satellites = 0;                 ///< used by the receiver
  double hdop = 0;
  /// Age of the corrections as the receiver sees it [s], -1 if not reported.
  double correctionAge = -1;
};

/// The corrections sent to the receiver.
struct OutputState {
  bool active = false; ///< observations were sent recently
  double age = -1;     ///< of the last epoch sent
  uint64_t epochs = 0, bytes = 0;
  int week = 0;          ///< GPS week of the last epoch
  double timeOfWeek = 0; ///< GPS seconds of week of the last epoch
  int satellites = 0;    ///< in the last epoch
  // why satellites with corrections were left out of the last attempt
  int noCorrections = 0; ///< no complete set of corrections
  int noEphemeris = 0;   ///< no matching, healthy broadcast ephemeris
  int belowMask = 0;     ///< too low in the sky
  int noAtmosphere = 0;  ///< not covered by the atmosphere corrections
  /// The satellites left out of the last attempt, each with its reason.
  std::vector<std::string> leftOut;
  bool stationSet = false;
  /// Announced position of the virtual reference station.
  double stationLatitude = 0, stationLongitude = 0; ///< [deg]
  double stationHeight = 0;                         ///< [m]
};

/// The overall condition, the most advanced one that applies.
enum class Stage {
  NoCorrectionInput, ///< no data from DAB
  NoReceiver,        ///< no data from the GNSS receiver
  NoPosition,        ///< the receiver reports no position yet
  Acquiring,         ///< waiting for a complete set of corrections
  Sending,           ///< corrections go to the receiver
  RtkFloat,          ///< ... and it reports an RTK float solution
  RtkFixed           ///< ... and it reports an RTK fixed solution
};

inline const char *name(Stage s) {
  switch (s) {
  case Stage::NoCorrectionInput:
    return "no correction input";
  case Stage::NoReceiver:
    return "no receiver";
  case Stage::NoPosition:
    return "no position";
  case Stage::Acquiring:
    return "acquiring corrections";
  case Stage::Sending:
    return "sending corrections";
  case Stage::RtkFloat:
    return "RTK float";
  case Stage::RtkFixed:
    return "RTK fixed";
  }
  return "?";
}

struct State {
  Stage stage = Stage::NoCorrectionInput;
  InputState dab, receiver;
  ReceiverInfo device; ///< identification and setup of the receiver
  SsrState ssr;
  SystemState gps, glonass, galileo, beidou;
  RoverState rover;
  OutputState output;
};

} // namespace zzssr
