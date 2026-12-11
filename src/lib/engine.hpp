#pragma once
/// \file
/// The public interface of the library: SSR corrections and receiver output
/// in, RTCM observation corrections for that receiver out.
///
///     DAB receiver ── bytes ──> correctionInput() ┐
///                                                 ├─ poll() ──> Output
///     GNSS receiver ─ bytes ──> receiverInput()  ─┘             (to receiver)
///                                   state() ──> LEDs, displays
///
/// The engine owns no file, socket, serial port, thread or clock, so the way
/// the two receivers are connected can be exchanged freely. The application
///   - feeds whatever bytes arrive, in pieces of any size,
///   - passes the current time of a monotonic clock in seconds with every call,
///   - calls poll() at least once a second and at nextDeadline(),
///   - forwards what the Output receives to the GNSS receiver.
///
/// An engine must only be used from one thread at a time.
///
/// This header depends on the standard library only.

#include "lib/logger.hpp"
#include "lib/receiver_settings.hpp"
#include "lib/state.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <istream>
#include <memory>
#include <optional>
#include <string>

namespace zzssr {

struct Config {
  /// Satellite antenna patterns in ANTEX format, read by the constructor. Must
  /// match what the correction service uses (SAPOS: a current igs20.atx).
  std::istream *antennas = nullptr;
  /// Datum definitions in the usual datum file format, read by the constructor.
  /// Needed if the two frames differ.
  std::istream *datums = nullptr;
  std::string ssrDatum = "ITRF20";     ///< frame of the corrections
  std::string refDatum = "ETRF_R2025"; ///< frame of the resulting positions

  /// Distance of the virtual reference station north of the receiver [m].
  double stationOffset = 100;
  /// Time of the correction epoch relative to the GGA that triggers it [s].
  double epochOffset = 1;
  /// Time between a GGA and sending the epoch [s].
  double outputDelay = 0.8;
  /// Satellites below this elevation are left out [rad].
  double elevationMask = 0.05;
  /// Send SPARTN instead of RTCM to receivers that understand it (see
  /// acceptsSpartn()); all others get RTCM. Without receiver identification
  /// (receiver.enabled off) RTCM is sent. Needs a build with SPARTN support;
  /// the engine throws otherwise.
  bool spartn = false;
  /// Log what is sent to the receiver and what it makes of it. Needs `spartn`;
  /// the setup also enables the receiver's status messages.
  bool spartnDebug = false;
  /// Log every SPARTN frame sent as hex.
  bool spartnDebugRaw = false;
  /// Write every SPARTN frame sent to this file, for other decoders.
  std::string spartnDump;
  /// Epoch of the SPARTN corrections relative to the GGA that triggers them
  /// [s]. The receiver drops corrections stamped later than its own time, so
  /// this is not positive; the frames are sent `outputDelay` after the GGA.
  double spartnEpochOffset = 0;
  /// Continuity credited to corrections when first seen [s], see
  /// spartn::GeneratorOptions::initialContinuity.
  double spartnContinuity = 0;
  /// Identifiers of the solution and its area, as the service has them; the
  /// spacing [deg] of the area's grid nodes.
  int spartnSiou = 0, spartnArea = 0, spartnAiou = 0;
  double spartnSpacing = 0.2;
  int spartnNodes = 5;         ///< grid points per side, 2..8
  bool spartnConstant = false; ///< atmosphere polynomials with a constant only
  /// As the generator has them: user range error 0..7, ionosphere quality
  /// 0..15, troposphere quality 0..7, solution id 0..127, processor id 0..15.
  int spartnUre = 2, spartnIonoQuality = 5, spartnTropoQuality = 3;
  int spartnSolution = 1, spartnProcessor = 0;
  /// Area and atmosphere are sent this often [s].
  double spartnAtmosphereInterval = 10;
  /// Area and atmosphere are stamped this long before the epoch [s].
  double spartnAtmosphereLag = 0;
  /// Tests of the receiver: corrections all zero; no atmosphere.
  bool spartnZero = false, spartnNoAtmosphere = false;
  bool spartnNoIonosphere = false, spartnNoTroposphere = false;
  bool spartnGadOnly = false, spartnNoGad = false, spartnEmptyHpac = false;
  /// Identification and configuration of the receiver.
  ReceiverSettings receiver;
};

/// Receives everything to be passed to the GNSS receiver: the RTCM frames of
/// one epoch, or a command of the receiver setup.
using Output = std::function<void(const uint8_t *data, size_t size)>;

class Engine {
public:
  /// \param logger  must outlive the engine
  /// Throws std::runtime_error if the configuration cannot be used.
  Engine(const Config &config, Logger &logger, Output output);
  ~Engine();
  Engine(const Engine &) = delete;
  Engine &operator=(const Engine &) = delete;

  /// Bytes from the DAB receiver: a stream of RTCM 3 frames carrying SSRZ and
  /// broadcast ephemerides. Damaged data is skipped.
  void correctionInput(const uint8_t *data, size_t size, double now);

  /// The connection to the receiver was (re)established: identify and
  /// configure it anew. Without this call setup starts with the first data, and
  /// again when data returns after a silence of some seconds.
  void receiverConnected(double now);

  /// Bytes from the GNSS receiver: NMEA GGA sentences and the answers to setup
  /// requests are used; everything else in the stream is ignored.
  void receiverInput(const uint8_t *data, size_t size, double now);

  /// Send what is due and notice what has timed out.
  void poll(double now);

  /// When poll() next has something to do, if anything is scheduled.
  std::optional<double> nextDeadline() const;

  State state(double now) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace zzssr
