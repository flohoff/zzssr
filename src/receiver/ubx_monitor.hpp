#pragma once
/// \file
/// What a u-blox receiver says about the correction data it was given:
/// UBX-RXM-COR (which message was received and used) and UBX-NAV-SIG (which
/// corrections are applied per signal). Both have to be enabled on the port,
/// see ReceiverSettings::spartnDebug.

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace receiver {

class UbxMonitor {
public:
  /// Seconds between two summaries.
  static constexpr double kInterval = 10;

  /// Bytes from the receiver, anything else in the stream is skipped.
  /// \return lines to log: a line when a correction message is seen for the
  ///         first time or its status changes, and now and then a summary
  std::vector<std::string> input(const uint8_t *data, size_t size, double now);

  /// The name of a SPARTN message, e.g. "OCB GPS" for type 0, subtype 0.
  static std::string spartnName(int type, int subtype);

private:
  /// How often a kind of message was received since the last summary.
  struct Counts {
    int used = 0, notUsed = 0, unknown = 0, erroneous = 0;
  };

  void frame(uint8_t cls, uint8_t id, const std::vector<uint8_t> &payload,
             std::vector<std::string> &lines);
  void correction(const std::vector<uint8_t> &payload,
                  std::vector<std::string> &lines);
  void signals(const std::vector<uint8_t> &payload);
  void comms(const std::vector<uint8_t> &payload);
  std::string summary() const;

  std::vector<uint8_t> buffer_;
  std::map<std::string, Counts> counts_;    ///< by kind, since the summary
  std::map<std::string, std::string> last_; ///< last status by kind
  std::string signals_;                     ///< the latest UBX-NAV-SIG
  /// The latest pseudorange residuals, a line per satellite system.
  std::vector<std::string> residuals_;
  /// The latest UBX-MON-COMMS record of the USB port, and what was reported.
  struct Comms {
    bool known = false;
    uint32_t spartn = 0, skipped = 0, bytes = 0, overruns = 0;
    uint32_t reportedSpartn = 0, reportedSkipped = 0;
  } comms_;
  double summarised_ = -1;
};

} // namespace receiver
