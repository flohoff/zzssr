#pragma once
/// \file
/// Identification and configuration of the GNSS receiver.
///
/// A state machine without I/O of its own: it is fed the bytes the receiver
/// sends, hands requests to a callback, and is polled for timeouts.
///
///     restart() ──> ask "who are you?" ──> send settings one by one ──> Ready
///                     │ no answer                  │ no answer
///                     └──> Unknown                 └──> Retrying
///                            └── later: start over ──┘
///
/// A receiver that is still booting answers late or not at all, so failures are
/// retried: soon at first, then less often.
///
/// Identification: Unicore receivers (UM980 and relatives) answer the ASCII
/// command VERSIONA, u-blox receivers the binary poll UBX-MON-VER, Quectel
/// modules (LC29H series) the sentence PQTMVERNO. Settings are implemented for
/// Unicore, for u-blox generation 9 and later (protocol 27+, e.g. ZED-X20P) and
/// for the Quectel LC29H(BA, CA, DA, EA).
///
/// u-blox: one UBX-CFG-VALSET into the RAM layer, answered by UBX-ACK. Never
/// saved.
///
/// Unicore: volatile commands only, sent on every setup.
///
/// Quectel: these modules take their settings (rover mode, satellite systems,
/// position rate) only after saving them and restarting. To spare the flash
/// memory the current values are read first, and written only if they differ:
///
///     read ──> equal: done
///       └────> write ──> [engine off] ──> save ──> [engine on] ──> reboot
///
/// The engine is switched off around saving if the rate is above 1 Hz, as the
/// protocol specification demands. Saving happens at most once per run, so a
/// module that does not take the values cannot be worn out. The reboot command
/// PAIR023 is not in the specification; if it has no effect, the module needs a
/// power cycle.

#include "lib/logger.hpp"
#include "lib/receiver_settings.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace receiver {

class Setup {
public:
  using Output = std::function<void(const uint8_t *data, size_t size)>;

  /// Time to wait for an answer [s].
  static constexpr double kTimeout = 1;
  /// Attempts per request.
  static constexpr int kAttempts = 3;
  /// Pause before the first new attempt after a failure [s]; it doubles up to
  /// kLongestRetry.
  static constexpr double kRetry = 5, kLongestRetry = 30;
  /// Time a reset receiver is given to start again before it is asked [s].
  static constexpr double kResetPause = 8;

  /// Throws std::runtime_error for settings that cannot be applied.
  Setup(const zzssr::ReceiverSettings &settings, zzssr::Logger &logger,
        Output output);

  /// Start over: the receiver was (re)connected or may have restarted.
  void restart(double now);
  /// Whether restart() has been called at all.
  bool started() const { return started_; }
  /// Bytes from the receiver.
  void input(const uint8_t *data, size_t size, double now);
  /// Handle timeouts.
  void poll(double now);
  /// When poll() next has something to do.
  std::optional<double> nextDeadline() const;

  const zzssr::ReceiverInfo &info() const { return info_; }

  /// The sentence "$body*checksum".
  static std::string sentence(const std::string &body);

  /// The Unicore commands that realise the settings, in sending order.
  static std::vector<std::string>
  unicoreCommands(const zzssr::ReceiverSettings &settings);

  /// The UBX-CFG-VALSET frame (RAM layer) that realises the settings.
  static std::string ubloxValset(const zzssr::ReceiverSettings &settings);

  /// The UBX-CFG-RST frame: controlled software reset, hot start.
  static std::string ubloxReset();

private:
  enum class Probe { Unicore, Ublox, Quectel };
  enum class Dialect { Unicore, Ublox, Quectel };

  void note(zzssr::Severity severity, const std::string &text);
  void send(const std::string &line);
  void probe(double now);
  void command(double now);
  void identified(const std::string &vendor, const std::string &model,
                  const std::string &firmware, double now);
  /// Reset the receiver and identify it again once it is back.
  void resetUblox(double now);
  void line(const std::string &text, double now);
  void ubx(double now);
  void next(double now);
  /// Give up for now and start over later.
  void later(zzssr::ReceiverInfo::Setup state, const std::string &why,
             double now);
  void detect(double now);
  void startQuectel(double now);
  void quectelReply(const std::vector<std::string> &fields, double now);
  /// Called when the queries are answered: queue what has to be changed.
  void planQuectelWrites();
  void planQuectelSave();

  zzssr::ReceiverSettings settings_;
  zzssr::Logger &logger_;
  Output output_;
  zzssr::ReceiverInfo info_;
  bool started_ = false;
  Probe probe_ = Probe::Unicore;
  int attempts_ = 0;
  int failures_ = 0; ///< setups given up since the last restart()
  double deadline_ = 0;
  std::deque<std::string> commands_; ///< still to be sent, front one in flight
  Dialect dialect_ = Dialect::Unicore;
  // Quectel: what the queries found to be different
  std::vector<std::string> writes_;
  bool fastRate_ = false;  ///< current or wanted rate above 1 Hz
  bool engineOff_ = false; ///< the GNSS engine has been switched off
  bool saved_ = false;     ///< settings were saved once; survives restart()
  bool reset_ = false; ///< a u-blox was reset for SPARTN; survives restart()
  int accepted_ = 0;   ///< writes the module took, to be saved
  std::set<std::string> refused_; ///< writes it refused; survives restart()
  std::string line_;              ///< text line being assembled
  std::vector<uint8_t> frame_;    ///< UBX frame being assembled
  int protocol_ = 0;              ///< u-blox protocol version, 0 if unknown
};

} // namespace receiver
