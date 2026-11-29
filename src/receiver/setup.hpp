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
/// command VERSIONA, u-blox receivers the binary poll UBX-MON-VER. Settings
/// are implemented for Unicore only. Only volatile commands are used; nothing
/// is ever saved in the receiver.

#include "lib/logger.hpp"
#include "lib/receiver_settings.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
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

  /// The Unicore commands that realise the settings, in sending order.
  static std::vector<std::string>
  unicoreCommands(const zzssr::ReceiverSettings &settings);

private:
  enum class Probe { Unicore, Ublox };

  void note(zzssr::Severity severity, const std::string &text);
  void send(const std::string &line);
  void probe(double now);
  void command(double now);
  void identified(const std::string &vendor, const std::string &model,
                  const std::string &firmware, double now);
  void line(const std::string &text, double now);
  void ubx(double now);
  void next(double now);
  /// Give up for now and start over later.
  void later(zzssr::ReceiverInfo::Setup state, const std::string &why,
             double now);
  void detect(double now);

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
  std::string line_;                 ///< text line being assembled
  std::vector<uint8_t> frame_;       ///< UBX frame being assembled
};

} // namespace receiver
