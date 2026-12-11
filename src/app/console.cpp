#include "app/console.hpp"

#include <cstdarg>
#include <ctime>

namespace app {

namespace {
std::string format(const char *pattern, ...) {
  char text[256];
  va_list arguments;
  va_start(arguments, pattern);
  std::vsnprintf(text, sizeof text, pattern, arguments);
  va_end(arguments);
  return text;
}

std::string input(const char *name, const zzssr::InputState &s,
                  const char *unit) {
  if (s.age < 0)
    return format("%-9s no data yet", name);
  return format("%-9s %-4s last %.0f s ago, %llu bytes, %llu %s", name,
                s.alive ? "ok" : "DEAD", s.age,
                static_cast<unsigned long long>(s.bytes),
                static_cast<unsigned long long>(s.frames), unit);
}

/// One correction type as "name age" with a mark if it is missing.
std::string part(const char *name, const zzssr::PartState &p) {
  if (!p.expected)
    return "";
  if (p.age < 0)
    return format("  %s MISSING", name);
  return format("  %s %.0fs%s", name, p.age, p.current ? "" : " OLD");
}
} // namespace

void StreamLogger::log(zzssr::Severity severity, const char *source,
                       const std::string &message) {
  if (!wants(severity))
    return;
  static const char *const names[] = {"DEBUG", "INFO ", "WARN ", "ERROR"};
  if (stamps_) {
    char stamp[32];
    std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    std::strftime(stamp, sizeof stamp, "%F %T", &local);
    std::fprintf(out_, "%s ", stamp);
  }
  std::fprintf(out_, "%s %s: %s\n", names[static_cast<int>(severity)], source,
               message.c_str());
  std::fflush(out_);
}

std::optional<zzssr::GnssSelection> parseSystems(const std::string &list) {
  zzssr::GnssSelection g{false, false, false, false, false};
  size_t from = 0;
  while (true) {
    size_t comma = list.find(',', from);
    std::string name = list.substr(from, comma - from);
    if (name == "gps")
      g.gps = true;
    else if (name == "glonass" || name == "glo")
      g.glonass = true;
    else if (name == "galileo" || name == "gal")
      g.galileo = true;
    else if (name == "beidou" || name == "bds")
      g.beidou = true;
    else if (name == "qzss")
      g.qzss = true;
    else
      return std::nullopt;
    if (comma == std::string::npos)
      return g;
    from = comma + 1;
  }
}

std::optional<zzssr::Severity> parseSeverity(const std::string &name) {
  if (name == "debug")
    return zzssr::Severity::Debug;
  if (name == "info")
    return zzssr::Severity::Info;
  if (name == "warning")
    return zzssr::Severity::Warning;
  if (name == "error")
    return zzssr::Severity::Error;
  return std::nullopt;
}

std::vector<std::string> describe(const zzssr::State &s) {
  std::vector<std::string> lines;
  lines.push_back(std::string("== ") + zzssr::name(s.stage));
  lines.push_back(
      input("DAB", s.dab, "frames") +
      format(", %llu bad", static_cast<unsigned long long>(s.dab.errors)));
  lines.push_back(input("receiver", s.receiver, "GGA"));
  if (s.device.setup != zzssr::ReceiverInfo::Setup::Idle) {
    std::string device =
        std::string("device    ") + zzssr::name(s.device.setup);
    if (!s.device.model.empty())
      device += ": " + s.device.vendor + " " + s.device.model + ", firmware " +
                s.device.firmware;
    if (s.device.failedCommands)
      device += format(", %d settings rejected", s.device.failedCommands);
    lines.push_back(device);
  }

  const zzssr::SsrState &c = s.ssr;
  lines.push_back(
      format("SSR       %s: time %s, metadata %s, groups %s, grids %d; "
             "decoded %llu, waiting %llu, failed %llu",
             c.complete ? "complete" : "INCOMPLETE", c.timeKnown ? "ok" : "-",
             c.metadata ? "ok" : "-", c.satelliteGroups ? "ok" : "-", c.grids,
             static_cast<unsigned long long>(c.messages),
             static_cast<unsigned long long>(c.pending),
             static_cast<unsigned long long>(c.errors)));
  std::string ages = part("clock", c.highRate) + part("orbit", c.lowRate) +
                     part("iono-global", c.globalIono) +
                     part("iono-regional", c.regionalIono) +
                     part("iono-grid", c.griddedIono) +
                     part("tropo-regional", c.regionalTropo) +
                     part("tropo-grid", c.griddedTropo);
  if (!ages.empty())
    lines.push_back("         " + ages);
  std::string systems = "satellites corrected/with ephemeris/sent:";
  for (auto [name, n] : {std::pair{"GPS", &s.gps},
                         {"GLONASS", &s.glonass},
                         {"Galileo", &s.galileo},
                         {"BeiDou", &s.beidou}})
    systems +=
        format("  %s %d/%d/%d", name, n->corrected, n->withEphemeris, n->sent);
  lines.push_back(systems);

  const zzssr::OutputState &o = s.output;
  if (o.age < 0)
    lines.push_back("output    nothing sent yet");
  else
    lines.push_back(format(
        "output    %-4s %.0f s ago, %d satellites, %llu epochs, %llu bytes",
        o.active ? "ok" : "OFF", o.age, o.satellites,
        static_cast<unsigned long long>(o.epochs),
        static_cast<unsigned long long>(o.bytes)));
  if (o.noCorrections || o.noEphemeris || o.noAtmosphere || o.belowMask)
    lines.push_back(format("          left out: %d no corrections, %d no "
                           "ephemeris, %d no atmosphere, %d low",
                           o.noCorrections, o.noEphemeris, o.noAtmosphere,
                           o.belowMask));
  if (!o.leftOut.empty()) {
    std::string names;
    for (const std::string &s : o.leftOut)
      names += (names.empty() ? "" : ", ") + s;
    lines.push_back("          " + names);
  }

  const zzssr::RoverState &r = s.rover;
  if (!r.known) {
    lines.push_back("position  unknown");
  } else {
    std::string line = format(
        "position  %.8f %.8f %.3f  quality %d, %d satellites, HDOP %.1f",
        r.latitude, r.longitude, r.height, r.quality, r.satellites, r.hdop);
    if (r.correctionAge >= 0)
      line += format(", correction age %.1f s", r.correctionAge);
    lines.push_back(line);
  }
  return lines;
}

} // namespace app
