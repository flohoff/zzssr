#pragma once
/// \file
/// What the program shows: the logger handed to the library and the text form
/// of the library's state.

#include "lib/logger.hpp"
#include "lib/state.hpp"

#include <cstdio>
#include <optional>
#include <string>
#include <vector>

namespace app {

/// Writes "time severity source: message" lines to a stdio stream.
class StreamLogger : public zzssr::Logger {
public:
  /// \param minimum  least severe messages to show
  /// \param out      not closed by the logger
  /// \param stamps   whether to prefix lines with the local date and time
  StreamLogger(zzssr::Severity minimum, std::FILE *out, bool stamps = true)
      : minimum_(minimum), out_(out), stamps_(stamps) {}

  void log(zzssr::Severity severity, const char *source,
           const std::string &message) override;
  bool wants(zzssr::Severity severity) const override {
    return severity >= minimum_;
  }

private:
  zzssr::Severity minimum_;
  std::FILE *out_;
  bool stamps_;
};

/// A list such as "gps,galileo,beidou" (also glo, gal, bds) as the systems the
/// receiver shall track; nothing for an unknown name or an empty list.
std::optional<zzssr::GnssSelection> parseSystems(const std::string &list);

/// "debug", "info", "warning" or "error".
std::optional<zzssr::Severity> parseSeverity(const std::string &name);

/// The state as a few lines of text.
std::vector<std::string> describe(const zzssr::State &state);

} // namespace app
