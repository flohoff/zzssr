#pragma once
/// \file
/// The whole conversion: correction stream and rover position in, RTCM
/// observations out. No input or output of its own.

#include "convert/observation.hpp"
#include "io/nmea.hpp"
#include "rtcm/encoder.hpp"
#include "ssrz/decoder.hpp"

#include <optional>
#include <vector>

namespace convert {

struct ConverterOptions {
  /// Distance of the virtual station north of the rover [m]. A small offset
  /// keeps rover and station apart without costing accuracy.
  double stationOffset = 100;
  /// Epoch of the output relative to the rover time of the GGA [s].
  double epochOffset = 1;
  ObservationOptions observation;
};

/// Result of one epoch.
struct Epoch {
  gnss::GpsTime time;
  std::vector<SatelliteObservation> observations;
  std::vector<uint8_t> rtcm;
  BuildStats stats;
};

class Converter {
public:
  /// \param datum  from the frame of the announced station coordinates (and of
  ///               the rover) to the frame of the corrections
  explicit Converter(const DatumTransform &datum,
                     const ConverterOptions &options = {});

  /// What an input payload turned out to be.
  struct Input {
    std::optional<ssrz::Result> ssrz; ///< set for SSRZ messages
    int ephemerides = 0; ///< new ephemerides, including ones held back before
  };

  /// One RTCM3 payload of the input stream: SSRZ or ephemeris.
  Input input(const std::vector<uint8_t> &payload);

  /// A rover position. The first one with a fix places the virtual station,
  /// which then stays where it is.
  /// \return the epoch to send for this fix; nothing without a fix, before the
  ///         time is known from the stream, or for a repeated or slightly
  ///         earlier time
  std::optional<Epoch> rover(const io::GgaFix &fix);

  const std::optional<gnss::Vec3> &station() const { return station_; }
  const osr::CorrectionStore &corrections() const { return corrections_; }
  const eph::EphemerisStore &ephemerides() const { return ephemerides_; }
  const ssrz::Decoder &decoder() const { return decoder_; }

private:
  DatumTransform datum_;
  ConverterOptions options_;
  ssrz::Decoder decoder_;
  eph::EphemerisStore ephemerides_;
  osr::CorrectionStore corrections_;
  ObservationBuilder builder_;
  rtcm::Encoder encoder_;
  /// Ephemerides received before the time was known.
  std::vector<std::vector<uint8_t>> waiting_;
  std::optional<gnss::Vec3> station_;
  std::optional<gnss::GpsTime> last_;
  int leapSeconds_ = 18;
};

} // namespace convert
