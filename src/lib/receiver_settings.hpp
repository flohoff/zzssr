#pragma once
/// \file
/// What the application wants of the GNSS receiver, and what is known of it.

#include <string>

namespace zzssr {

/// Satellite systems to track and to send corrections for.
struct GnssSelection {
  bool gps = true, glonass = true, galileo = true, beidou = true, qzss = true;
};

/// Receiver configuration, applied every time the receiver (re)appears.
///
/// Normally nothing is stored in the receiver, so a power cycle brings back its
/// own settings. Exception: the Quectel LC29H RTK modules accept these settings
/// only by saving them and restarting. That is done when they differ from what
/// the module already has.
struct ReceiverSettings {
  /// Identify the receiver and configure it. Off: send nothing but
  /// corrections.
  bool enabled = true;
  /// Position (GGA) reports per second: 1, 2, 5, 10 or 20; 0 = leave as it is.
  int positionRate = 0;
  /// Apply `systems`; otherwise the receiver's selection is left as it is and
  /// all systems are sent. The output is limited even if `enabled` is off.
  bool selectSystems = false;
  GnssSelection systems;
  /// Reset a receiver that takes SPARTN once before it is configured, as the
  /// manufacturer advises when the correction format changes (see
  /// acceptsSpartn()). Needs `enabled`.
  bool spartnReset = false;
  /// Make a u-blox receiver output UBX-RXM-COR and UBX-NAV-SIG on USB, which
  /// tell what it does with the corrections (see UbxMonitor).
  bool spartnDebug = false;
};

/// The receiver as far as it has been identified.
struct ReceiverInfo {
  enum class Setup {
    Idle,        ///< nothing to do yet, or setup disabled
    Detecting,   ///< asking the receiver what it is
    Configuring, ///< sending settings
    Ready,       ///< identified and, if requested, configured
    Unknown,     ///< no answer to any identification request; retried later
    Retrying     ///< a setting stayed unanswered; setup is repeated later
  };
  Setup setup = Setup::Idle;
  std::string vendor, model, firmware; ///< empty until identified
  int failedCommands = 0;              ///< settings the receiver did not accept
};

/// Whether the receiver takes SPARTN corrections as the library writes them:
/// unencrypted OCB, HPAC and area messages for GPS, Galileo and BeiDou. True
/// for the u-blox ZED-X20P.
inline bool acceptsSpartn(const ReceiverInfo &info) {
  return info.vendor == "u-blox" && info.model.rfind("ZED-X20", 0) == 0;
}

inline const char *name(ReceiverInfo::Setup s) {
  switch (s) {
  case ReceiverInfo::Setup::Idle:
    return "not set up";
  case ReceiverInfo::Setup::Detecting:
    return "detecting";
  case ReceiverInfo::Setup::Configuring:
    return "configuring";
  case ReceiverInfo::Setup::Ready:
    return "ready";
  case ReceiverInfo::Setup::Unknown:
    return "unknown type";
  case ReceiverInfo::Setup::Retrying:
    return "setup failed, retrying";
  }
  return "?";
}

} // namespace zzssr
