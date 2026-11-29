#include "io/nmea.hpp"

#include <cmath>
#include <cstdlib>

namespace io {

namespace {

/// A decimal number filling the whole field.
std::optional<double> number(const std::string &s) {
  if (s.empty())
    return std::nullopt;
  char *end = nullptr;
  double v = std::strtod(s.c_str(), &end);
  if (end != s.c_str() + s.size() || !std::isfinite(v))
    return std::nullopt;
  return v;
}

/// NMEA angle "dddmm.mmmm" with hemisphere letter to degrees.
std::optional<double> angle(const std::string &value, const std::string &side,
                            char positive, char negative, double limit) {
  auto v = number(value);
  if (!v || *v < 0 || side.size() != 1 ||
      (side[0] != positive && side[0] != negative))
    return std::nullopt;
  double whole = std::floor(*v / 100);
  double degrees = whole + (*v - 100 * whole) / 60;
  if (degrees > limit)
    return std::nullopt;
  return side[0] == positive ? degrees : -degrees;
}

} // namespace

std::optional<GgaFix> parseGga(const std::string &line) {
  // $<talker>GGA,...*<checksum>
  size_t star = line.rfind('*');
  if (line.size() < 7 || line[0] != '$' || line.compare(3, 4, "GGA,") != 0 ||
      star == std::string::npos || star + 3 > line.size())
    return std::nullopt;
  unsigned sum = 0;
  for (size_t i = 1; i < star; ++i)
    sum ^= static_cast<unsigned char>(line[i]);
  char *end = nullptr;
  std::string check = line.substr(star + 1, 2);
  if (std::strtoul(check.c_str(), &end, 16) != sum || end != check.c_str() + 2)
    return std::nullopt;

  std::vector<std::string> f;
  size_t from = 0;
  while (true) {
    size_t comma = line.find(',', from);
    if (comma == std::string::npos || comma > star) {
      f.push_back(line.substr(from, star - from));
      break;
    }
    f.push_back(line.substr(from, comma - from));
    from = comma + 1;
  }
  // 1 time, 2/3 latitude, 4/5 longitude, 6 quality, 7 satellites, 8 HDOP,
  // 9 altitude, 11 separation, 13 age of differential data
  if (f.size() < 12)
    return std::nullopt;
  auto time = number(f[1]);
  auto lat = angle(f[2], f[3], 'N', 'S', 90);
  auto lon = angle(f[4], f[5], 'E', 'W', 180);
  auto quality = number(f[6]);
  auto altitude = number(f[9]);
  auto separation = number(f[11]);
  if (!time || !lat || !lon || !quality || !altitude)
    return std::nullopt;
  double hours = std::floor(*time / 10000);
  double minutes = std::floor((*time - hours * 10000) / 100);
  double seconds = *time - hours * 10000 - minutes * 100;
  if (*time < 0 || hours > 23 || minutes > 59 || seconds >= 61)
    return std::nullopt;

  GgaFix fix;
  fix.timeOfDay = hours * 3600 + minutes * 60 + seconds;
  fix.position = {gnss::radians(*lat), gnss::radians(*lon),
                  *altitude + separation.value_or(0)};
  fix.quality = static_cast<int>(*quality);
  fix.satellites = static_cast<int>(number(f[7]).value_or(0));
  fix.hdop = number(f[8]).value_or(0);
  if (f.size() > 13)
    fix.correctionAge = number(f[13]).value_or(-1);
  return fix;
}

std::vector<std::string> LineSplitter::feed(const char *data, size_t size) {
  std::vector<std::string> lines;
  for (size_t i = 0; i < size; ++i) {
    char c = data[i];
    if (c == '$') {
      pending_ = "$"; // a new start discards whatever was incomplete
    } else if (!pending_.empty()) {
      if (c == '\r' || c == '\n') {
        lines.push_back(pending_);
        pending_.clear();
      } else if (c < 0x20 || c > 0x7e || pending_.size() > 120) {
        pending_.clear(); // binary data or too long: no sentence
      } else {
        pending_ += c;
      }
    }
  }
  return lines;
}

gnss::GpsTime fromUtcTimeOfDay(double timeOfDay, const gnss::GpsTime &reference,
                               int leapSeconds) {
  // GPS and UTC days differ by the leap seconds only
  gnss::GpsTime utc = reference.plus(-leapSeconds);
  gnss::GpsTime t{utc.sec - utc.sec % 86400, 0};
  t = t.plus(timeOfDay);
  double d = t.since(utc);
  if (d > 43200)
    t = t.plus(-86400);
  else if (d <= -43200)
    t = t.plus(86400);
  return t.plus(leapSeconds);
}

} // namespace io
