#pragma once
#include <cmath>
#include <cstdint>

namespace gnss {

/// A point in GPS time.
///
/// Stored as whole seconds since the GPS epoch (1980-01-06) plus a fraction in
/// [0, 1). A single double would only resolve about 0.2 microseconds, during
/// which a satellite moves almost a millimetre.
struct GpsTime {
  int64_t sec = 0;
  double frac = 0;

  static constexpr int64_t kWeek = 604800;

  static GpsTime fromWeekTow(int week, double tow) {
    return GpsTime{week * kWeek, 0}.plus(tow);
  }
  int week() const { return static_cast<int>(sec / kWeek); }
  /// Seconds since the start of the GPS week.
  double tow() const { return static_cast<double>(sec % kWeek) + frac; }

  /// This time shifted by `seconds`.
  GpsTime plus(double seconds) const {
    double f = frac + seconds;
    double whole = std::floor(f);
    return {sec + static_cast<int64_t>(whole), f - whole};
  }
  /// Seconds from `other` to this time.
  double since(const GpsTime &other) const {
    return static_cast<double>(sec - other.sec) + (frac - other.frac);
  }
  bool operator<(const GpsTime &o) const { return since(o) < 0; }
  bool operator<=(const GpsTime &o) const { return since(o) <= 0; }
  bool operator==(const GpsTime &o) const {
    return sec == o.sec && frac == o.frac;
  }
};

/// Absolute time of an SSRZ 15 minute time tag (0..899 s): the time with that
/// tag which is closest to `reference`.
inline GpsTime resolveTimeTag(int tag, const GpsTime &reference) {
  GpsTime t{reference.sec - reference.sec % 900 + tag, 0};
  double d = t.since(reference);
  if (d > 450)
    t.sec -= 900;
  else if (d <= -450)
    t.sec += 900;
  return t;
}

} // namespace gnss
