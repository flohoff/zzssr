#include "convert/converter.hpp"
#include "ssrz/frame.hpp"

namespace convert {

namespace {
/// Earth radius for turning the station offset into a latitude difference [m].
constexpr double kRadius = 6370e3;
/// A rover time this far before the previous one means that the previous one
/// was wrong, or the receiver restarted [s].
constexpr double kTimeJump = 60;
/// Ephemerides held back while the time is unknown.
constexpr size_t kMaxWaiting = 500;
} // namespace

Converter::Converter(const DatumTransform &datum,
                     const ConverterOptions &options)
    : datum_(datum), options_(options),
      builder_(corrections_, ephemerides_, options.observation) {}

Converter::Input Converter::input(const std::vector<uint8_t> &payload) {
  Input in;
  if (ssrz::messageNumber(payload)) {
    in.ssrz = decoder_.decode(payload);
    const ssrz::Result &r = *in.ssrz;
    if (r.status != ssrz::Result::OK)
      return in;
    if (const auto *leap = std::get_if<ssrz::LeapSecond>(&r.message))
      leapSeconds_ = leap->current;
    corrections_.add(r.message, decoder_.metadata(),
                     [this](int id) { return decoder_.grid(id); });
  } else if (waiting_.size() < kMaxWaiting) {
    waiting_.push_back(payload);
  }
  if (corrections_.reference()) {
    for (const auto &p : waiting_)
      in.ephemerides += ephemerides_.add(p, *corrections_.reference());
    waiting_.clear();
  }
  return in;
}

std::optional<Epoch> Converter::rover(const io::GgaFix &fix) {
  if (fix.quality == 0)
    return std::nullopt;
  if (!station_) {
    gnss::LatLonHeight p = fix.position;
    p.lat += options_.stationOffset / kRadius;
    station_ = gnss::toEcef(p);
  }
  if (!corrections_.reference())
    return std::nullopt;
  gnss::GpsTime t = io::fromUtcTimeOfDay(
                        fix.timeOfDay, *corrections_.reference(), leapSeconds_)
                        .plus(options_.epochOffset);
  if (last_ && t <= *last_ && last_->since(t) < kTimeJump)
    return std::nullopt;
  last_ = t;
  Epoch e;
  e.time = t;
  e.observations = builder_.build(t, *station_, datum_, &e.stats);
  e.rtcm = encoder_.encode(t, *station_, e.observations);
  return e;
}

} // namespace convert
