#pragma once
/// \file
/// Internal interface of the decoder; not meant to be used from outside.

#include "ssrz/bits.hpp"
#include "ssrz/decoder.hpp"

#include <cmath>
#include <limits>
#include <set>

namespace ssrz {

/// Thrown for corrupt or unsupported data, becomes Result::ERROR.
struct DecodeError {
  std::string what;
};
/// Thrown if a dependency is missing, becomes Result::PENDING.
struct Pending {
  std::string what;
};

/// Decodes a single message and applies it to the Decoder state.
///
/// The parse functions follow the spec tables field by field; their order is
/// the transmission order. Failures are reported by exceptions, which keeps the
/// field sequences free of error handling. State is written only after a block
/// has been read completely.
///
/// Implementation is split into decoder.cpp (framework and primitives),
/// metadata.cpp (groups, metadata, grids) and corrections.cpp.
class Parser {
public:
  Parser(Decoder &d, const uint8_t *data, size_t size)
      : d_(d), r_(data, size) {}

  /// Parse the message body of type ZM<number>, including the message header.
  Message parse(int number);

private:
  Decoder &d_;
  BitReader r_;

  // --- primitive fields -----------------------------------------------------

  /// Unsigned integer of n bits.
  uint64_t u(unsigned n) {
    uint64_t v = r_.u(n);
    check();
    return v;
  }
  bool flag() { return u(1); }
  /// Signed integer of n bits as sign bit (1 = negative) and magnitude, not
  /// two's complement.
  int sint(unsigned n) {
    bool negative = flag();
    int v = static_cast<int>(u(n - 1));
    return negative ? -v : v;
  }
  /// IEEE-754 single precision.
  float f32() {
    uint32_t v = static_cast<uint32_t>(u(32));
    float f;
    static_assert(sizeof f == sizeof v);
    __builtin_memcpy(&f, &v, sizeof f);
    return f;
  }
  /// Prefix coded integer, see BitReader::prefix(). The upper bound turns
  /// corrupt data into an error before it is used as a loop count or size.
  int pc(unsigned n, unsigned db = 0, unsigned nmax = 0, int max = 1 << 24) {
    uint64_t v = r_.prefix(n, db, nmax);
    check();
    require(v <= static_cast<uint64_t>(max), "value out of range");
    return static_cast<int>(v);
  }
  void check() { require(r_.ok(), "message too short"); }
  static void require(bool ok, const char *what) {
    if (!ok)
      throw DecodeError{what};
  }
  /// A bit mask of n <= 32 bits (GNSS, signal and component masks).
  ///
  /// The spec numbers the bits of these masks from the "LSB", and bit 0 is the
  /// one transmitted *first*. So the n bits must not be read as one integer,
  /// which would mirror the mask: the i-th transmitted bit becomes bit i.
  uint32_t mask(unsigned n) {
    uint32_t m = 0;
    for (unsigned i = 0; i < n; ++i)
      m |= static_cast<uint32_t>(flag()) << i;
    return m;
  }
  /// n bits as a list of flags, the first transmitted bit first. Used for
  /// satellite, group and order masks, where the first bit is element 0.
  std::vector<bool> bitList(size_t n);

  /// One Rice coded integer with bin size parameter p: sign bit, quotient in
  /// unary, p bit remainder; the value is sign * (quotient * 2^p + remainder).
  /// "Negative zero" is the marker for an invalid value and yields NaN.
  /// The global VTEC message sends the quotient before the sign bit.
  double rice(int p, bool quotientFirst = false);

  /// An SSRZ Rice block: a scale factor indicator a and a bin size indicator b,
  /// followed by n values. The bin size parameter is p0 + b, and one integer
  /// step is worth resolution * 2^a. p0 and resolution come from the metadata.
  void riceBlock(int p0, double resolution, size_t n, double *out);

  /// Parse the message and require that only zero padding remains.
  void finish();
  friend class Decoder;

  // --- metadata (metadata.cpp) ----------------------------------------------
  void satGroups();              ///< ZMB011, stores the groups
  std::vector<SatId> satGroup(); ///< ZDB017, one group
  void metadataMessage();        ///< ZM012 body
  Timing timing();               ///< ZDB018
  /// Satellite dependent timing blocks (ZDB019) for `groups` satellite groups.
  std::vector<Timing> satTimings(size_t groups);
  /// Rice block definitions (ZDB021) of a satellite parameter with one entry
  /// in `resolution` per component.
  SatParam satParam(const std::vector<double> &resolution);
  SignalMask signalMask();   ///< ZDB020
  ModelParams modelParams(); ///< ZDB060
  /// Coefficient or parameter Rice block definitions (ZDB023 / ZDB027).
  std::vector<MaskRiceDef> maskRiceDefs(size_t maskBits, bool maskFirst);
  HighRateMeta highRateMeta();                     ///< ZMB001
  LowRateMeta lowRateMeta();                       ///< ZMB002
  GridIonoMeta gridIonoMeta();                     ///< ZMB003
  GridTropoMeta gridTropoMeta();                   ///< ZMB004
  RegIonoMeta regIonoMeta();                       ///< ZMB005
  VtecMeta vtecMeta();                             ///< ZMB006
  RegTropoMeta regTropoMeta();                     ///< ZMB007
  GridUpdate gridDefinition();                     ///< ZMB013, stores the grids
  Chain chain(double resolution, bool &hasHeight); ///< ZDB010
  LeapSecond leapSecond();                         ///< ZMB024

  // --- corrections (corrections.cpp) ----------------------------------------
  const SatGroups &groups() const; ///< throws Pending if unknown
  /// Read a group list bit mask over `groups` and return the union of the
  /// selected groups, sorted.
  std::vector<SatId> groupSats(const std::vector<std::vector<SatId>> &groups);
  /// For messages that rely on low rate messages: read their group list and
  /// return the satellites of those groups that have low rate corrections in
  /// the interval containing `time`. Throws Pending if the low rate message of
  /// that interval is missing for any of them.
  std::vector<SatId> activeSats(bool highRate, int time);
  /// Read the compressed satellite parameter blocks (ZDB003) of all components.
  /// Result is indexed [satellite][component].
  std::vector<std::vector<double>> satValues(const SatParam &param,
                                             const std::vector<SatId> &sats);
  /// Read one compressed gridded data block (ZDB006), one value per point.
  std::vector<double> gridData(const Grid &grid, double resolution, int p0);
  HighRate highRate();   ///< ZM001
  LowRate lowRate();     ///< ZM002
  GridIono gridIono();   ///< ZM003
  GridTropo gridTropo(); ///< ZM004
  RegIono regIono();     ///< ZM005
  Vtec vtec();           ///< ZM006
  RegTropo regTropo();   ///< ZM007
  TimeTag timeTag();     ///< ZM009
  StreamId streamId();   ///< ZM010
};

} // namespace ssrz
