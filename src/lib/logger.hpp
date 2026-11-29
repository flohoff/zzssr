#pragma once
/// \file
/// How the library reports what it does.
///
/// The library writes nothing to any stream or file itself. Everything it has
/// to say goes through a Logger that the application supplies; the application
/// decides what to show, where, and in which format.

#include <string>

namespace zzssr {

enum class Severity {
  Debug,   ///< per message and per epoch detail
  Info,    ///< state changes: data arriving, corrections starting, fix changes
  Warning, ///< something is wrong but the library carries on
  Error    ///< something does not work at all
};

class Logger {
public:
  virtual ~Logger() = default;

  /// One event.
  /// \param source   part of the library: "dab", "ssr", "receiver" or "output"
  /// \param message  one line without a newline
  virtual void log(Severity severity, const char *source,
                   const std::string &message) = 0;

  /// Whether messages of this severity are of any interest. The library skips
  /// composing those that are not.
  virtual bool wants(Severity) const { return true; }
};

} // namespace zzssr
