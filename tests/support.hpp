#pragma once
/// \file
/// Test helpers: an SSRZ *encoder*.
///
/// Unit tests need messages with exactly known content, including corner cases
/// that the recorded streams never show. These helpers build such messages
/// field by field. They are deliberately independent of the decoder: nothing
/// here calls into the code under test except the CRC.

#include "ssrz/decoder.hpp"
#include "ssrz/frame.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

namespace testing {

using Bytes = std::vector<uint8_t>;

/// Bit stream writer, most significant bit first.
class BitWriter {
public:
  BitWriter &u(uint64_t value, unsigned n) {
    for (unsigned i = n; i-- > 0;)
      bits_.push_back(i < 64 && (value >> i & 1));
    return *this;
  }
  BitWriter &flag(bool f) { return u(f, 1); }
  /// A literal such as "11 000"; spaces are ignored.
  BitWriter &raw(const std::string &s) {
    for (char c : s)
      if (c == '0' || c == '1')
        bits_.push_back(c == '1');
    return *this;
  }
  /// Prefix code PC(n, db, nmax).
  BitWriter &pc(uint64_t value, unsigned n, unsigned db = 0,
                unsigned nmax = 0) {
    for (;;) {
      uint64_t escape = (uint64_t{1} << n) - 1;
      if (value < escape)
        return u(value, n);
      u(escape, n);
      value -= escape;
      n += db;
      if (nmax && n > nmax)
        n = nmax;
    }
  }
  /// Sign and magnitude.
  BitWriter &sint(int value, unsigned n) {
    flag(value < 0);
    return u(std::abs(value), n - 1);
  }
  /// Bit mask transmitted with bit 0 first.
  BitWriter &mask(uint32_t m, unsigned n) {
    for (unsigned i = 0; i < n; ++i)
      flag(m >> i & 1);
    return *this;
  }
  /// A list of flags such as {1, 0, 1}.
  BitWriter &flags(const std::vector<int> &list) {
    for (int f : list)
      flag(f);
    return *this;
  }
  BitWriter &f32(float f) {
    uint32_t v;
    std::memcpy(&v, &f, sizeof v);
    return u(v, 32);
  }
  /// Rice coded integer with bin size p.
  BitWriter &rice(long value, unsigned p, bool quotientFirst = false) {
    return riceParts(value < 0, std::labs(value), p, quotientFirst);
  }
  /// The "negative zero" invalid marker.
  BitWriter &invalid(unsigned p, bool quotientFirst = false) {
    return riceParts(true, 0, p, quotientFirst);
  }
  /// SSRZ Rice block: scale indicator a, bin size indicator b, then values.
  /// kInvalid encodes an invalid entry.
  static constexpr long kInvalid = -999999999;
  BitWriter &block(const std::vector<long> &values, unsigned p0 = 0,
                   unsigned a = 0, unsigned b = 4) {
    pc(a, 2).pc(b, 2);
    for (long v : values)
      if (v == kInvalid)
        invalid(p0 + b);
      else
        rice(v, p0 + b);
    return *this;
  }
  BitWriter &append(const BitWriter &other) {
    bits_.insert(bits_.end(), other.bits_.begin(), other.bits_.end());
    return *this;
  }

  size_t size() const { return bits_.size(); }
  /// The bits, zero padded to whole bytes.
  Bytes bytes() const {
    Bytes out((bits_.size() + 7) / 8);
    for (size_t i = 0; i < bits_.size(); ++i)
      out[i / 8] |= bits_[i] << (7 - i % 8);
    return out;
  }

private:
  BitWriter &riceParts(bool negative, uint64_t magnitude, unsigned p,
                       bool quotientFirst) {
    if (!quotientFirst)
      flag(negative);
    for (uint64_t q = magnitude >> p; q; --q)
      flag(true);
    flag(false);
    if (quotientFirst)
      flag(negative);
    return u(magnitude & ((uint64_t{1} << p) - 1), p);
  }
  std::vector<bool> bits_;
};

/// Start of an SSRZ payload: RTCM type 4090, sub type 7, message type.
inline BitWriter message(int number) {
  BitWriter w;
  w.u(4090, 12).u(7, 4).pc(number - 1, 2, 1, 5);
  return w;
}

/// Wrap a payload into an RTCM3 frame.
inline Bytes frame(const Bytes &payload) {
  Bytes f{0xD3, uint8_t(payload.size() >> 8), uint8_t(payload.size())};
  f.insert(f.end(), payload.begin(), payload.end());
  uint32_t c = ssrz::crc24q(f.data(), f.size());
  for (int shift = 16; shift >= 0; shift -= 8)
    f.push_back(uint8_t(c >> shift));
  return f;
}

// ---------------------------------------------------------------------------
// A small synthetic service used by most decoder tests.
//
// Satellites: G01 G05, R02, E03 E11. One low rate and one high rate group.
// ---------------------------------------------------------------------------

constexpr uint32_t kG = 1u << ssrz::GPS, kR = 1u << ssrz::GLO,
                   kE = 1u << ssrz::GAL;

/// ZDB017 in list mode. `systems` maps GNSS index -> satellite IDs.
inline void satGroup(BitWriter &w,
                     const std::map<int, std::vector<int>> &systems) {
  uint32_t m = 0;
  for (const auto &[sys, ids] : systems)
    m |= 1u << sys;
  w.mask(m, 16);
  for (const auto &[sys, ids] : systems)
    w.u(ids.back(), 7);
  w.u(0, 4);
  for (const auto &[sys, ids] : systems)
    for (int i = 1; i <= ids.back(); ++i)
      w.flag(std::count(ids.begin(), ids.end(), i));
}

using Groups = std::vector<std::map<int, std::vector<int>>>;

inline Groups standardGroups() {
  return {{{ssrz::GPS, {1, 5}}, {ssrz::GLO, {2}}, {ssrz::GAL, {3, 11}}}};
}

inline Bytes zm011(const Groups &low, const Groups &high) {
  BitWriter w = message(11);
  w.pc(1, 8);
  w.u(low.size(), 5);
  for (const auto &g : low)
    satGroup(w, g);
  w.u(high.size(), 5);
  for (const auto &g : high)
    satGroup(w, g);
  return w.bytes();
}

/// One metadata block with its tag, type and size header.
inline BitWriter metaBlock(int tag, int type, const BitWriter &content) {
  BitWriter w;
  w.pc(tag, 8).pc(type, 8).u(content.size(), 13).append(content);
  return w;
}

inline Bytes zm012(int iod, const std::vector<BitWriter> &blocks) {
  BitWriter w = message(12);
  w.u(iod, 2);
  for (const auto &b : blocks)
    w.append(b);
  w.pc(0, 8); // end of list
  return w.bytes();
}

/// ZDB019: one timing block valid for all `groups` groups.
inline void satTiming(BitWriter &w, int groups, int interval = 30,
                      int offset = 0) {
  w.u(0, 5).u(interval, 6).u(offset, 6);
  for (int i = 0; i < groups; ++i)
    w.flag(true);
}

inline void model(BitWriter &w, int id, const std::vector<int32_t> &ints,
                  const std::vector<float> &floats = {}) {
  w.u(id, 8).u(0, 8).u(ints.size(), 8);
  for (int32_t v : ints)
    w.u(static_cast<uint32_t>(v), 32);
  w.u(floats.size(), 8);
  for (float f : floats)
    w.f32(f);
}

/// ZDB021: Rice blocks of a satellite parameter, one per system mask.
inline void satBlocks(BitWriter &w, const std::vector<uint32_t> &systems,
                      int components) {
  w.pc(systems.size(), 2, 1, 5);
  for (uint32_t m : systems) {
    w.mask(m, 16);
    for (int c = 0; c < components; ++c)
      w.pc(0, 2, 1, 5);
  }
}

inline void signalMask(BitWriter &w, const std::map<int, uint32_t> &signals) {
  uint32_t systems = 0;
  for (const auto &[sys, m] : signals)
    systems |= 1u << sys;
  w.mask(systems, 16);
  for (const auto &[sys, m] : signals)
    w.mask(m, 32);
}

/// ZMB001: high rate clock 0.1 mm, optionally radial orbit 0.2 mm.
inline BitWriter highRateMeta(bool orbit = false, int groups = 1) {
  BitWriter w;
  w.u(0, 5);
  satTiming(w, groups, 5);
  w.u(1, 2).pc(1, 10); // clock resolution 1 * 0.1 mm
  satBlocks(w, {kG | kR | kE}, 1);
  w.u(orbit, 2);
  if (orbit) {
    w.pc(2, 10);
    satBlocks(w, {kG | kR | kE}, 1);
  }
  return metaBlock(1, 1, w);
}

/// Signal bits used by the standard low rate metadata.
enum { G1C = 0, G2W = 11, G5Q = 15, R1C = 0, R2P = 2, R2C = 3 };
enum { E1C = 2, E5Q = 6, E7Q = 9 };

struct LowRateOptions {
  bool secondClock = false;
  bool velocity = false;
  /// Clock and orbit in one Rice block for all systems, or GPS apart.
  bool splitSystems = false;
  int groups = 1; ///< number of low rate satellite groups
};

/// ZMB002.
///  - clock C0 1 cm, C1 0.01 mm/s; orbit 0.1/0.4/0.8 mm; velocity 0.001 mm/s
///  - IOD widths G 8, R 7, E 10 bits
///  - code biases 0.1 mm: G 1C(ref) 2W 5Q, R 1C(ref) 2P 2C, E 1C(ref) 5Q 7Q
///  - phase biases: the same signals, range 10 cycles in 16 bits
inline BitWriter lowRateMeta(const LowRateOptions &o = {}) {
  BitWriter w;
  w.u(0, 5);
  satTiming(w, o.groups);
  w.mask(kG | kR | kE, 16).u(8, 4).u(7, 4).u(10, 4).pc(1, 2);
  std::vector<uint32_t> blocks{kG | kR | kE};
  if (o.splitSystems)
    blocks = {kG, kR | kE};
  w.u(o.secondClock ? 2 : 1, 2).pc(100, 10);
  if (o.secondClock)
    w.pc(1, 10);
  satBlocks(w, blocks, o.secondClock ? 2 : 1);
  w.u(3, 2).pc(1, 10).pc(4, 8).pc(8, 8);
  satBlocks(w, blocks, 3);
  w.u(o.velocity ? 3 : 0, 2);
  if (o.velocity) {
    w.pc(1, 10).pc(1, 10).pc(1, 10);
    satBlocks(w, blocks, 3);
  }
  w.pc(1, 11).pc(1, 2); // code resolution, one code bias block
  std::map<int, uint32_t> code{
      {ssrz::GPS, 1u << G2W | 1u << G5Q},
      {ssrz::GLO, 1u << R2P | 1u << R2C},
      {ssrz::GAL, 1u << E5Q | 1u << E7Q},
  };
  signalMask(w, code);
  w.pc(0, 2);
  signalMask(
      w,
      {{ssrz::GPS, 1u << G1C}, {ssrz::GLO, 1u << R1C}, {ssrz::GAL, 1u << E1C}});
  for (auto &[sys, m] : code)
    m |= sys == ssrz::GAL ? 1u << E1C : 1u;
  signalMask(w, code);
  w.pc(10, 5).pc(16, 5).pc(4, 5);
  w.flag(false); // no global satellite ionosphere
  return metaBlock(1, 2, w);
}

/// ZMB003: 0.001 TECU.
inline BitWriter gridIonoMeta() {
  BitWriter w;
  w.u(0, 5);
  satTiming(w, 1);
  w.pc(1, 4).pc(0, 2, 1, 5);
  return metaBlock(1, 3, w);
}

/// ZMB004: the given components with resolution (component + 1) * 1e-5.
inline BitWriter gridTropoMeta(uint32_t components = 1u << ssrz::WET) {
  BitWriter w;
  w.u(30, 6).u(0, 6);
  model(w, 6, {1, 2, 0, 0, 0});
  w.mask(components, 16);
  for (int c = 0; c < 3; ++c)
    if (components >> c & 1)
      w.pc(c + 1, 8).pc(0, 2, 1, 5);
  return metaBlock(2, 4, w);
}

/// ZMB005: `coefficients` polynomial terms, 0.001 TECU. `orderMasks` lists the
/// orders (bit mask) of each Rice block.
inline BitWriter regIonoMeta(int coefficients = 3,
                             std::vector<uint32_t> orderMasks = {1, 2}) {
  BitWriter w;
  w.u(0, 5);
  satTiming(w, 1);
  model(w, 8, {coefficients, 1, 60}, {450.f, 53.f, 10.f, 100.f});
  w.pc(1, 4);
  int orders = coefficients == 1 ? 1 : coefficients == 3 ? 2 : 3;
  w.pc(orderMasks.size(), 2, 1, 5);
  for (uint32_t m : orderMasks)
    w.mask(m, orders).pc(0, 2, 1, 5);
  return metaBlock(1, 5, w);
}

/// ZMB006: `coefficients` VTEC terms, 0.0001 TECU.
inline BitWriter vtecMeta(int coefficients = 1) {
  BitWriter w;
  w.u(60, 6).u(0, 6);
  model(w, 4, {coefficients, 1, 0, 0}, {0.f, 450.f});
  w.pc(1, 2, 1).pc(10, 8);
  return metaBlock(3, 6, w);
}

/// ZMB007 with the given region blocks, each built by troposphere helpers.
inline BitWriter regTropoMeta(const std::vector<BitWriter> &regions) {
  BitWriter w;
  w.pc(regions.size() - 1, 8); // highest region ID - 1
  w.pc(0, 3).pc(29, 6).pc(0, 6);
  for (size_t i = 0; i < regions.size(); ++i)
    w.flag(true);
  for (size_t i = 0; i < regions.size(); ++i) {
    w.append(regions[i]);
    w.flag(i + 1 < regions.size());
  }
  return metaBlock(3, 7, w);
}

/// A region with a constant dry term and a two parameter mapping improvement,
/// as the real services use.
inline BitWriter simpleRegion(int id) {
  BitWriter w;
  w.pc(id - 1, 8).sint(530, 11).sint(-100, 12).sint(100, 14);
  w.pc(60, 8).pc(190, 8);
  w.mask(1u << ssrz::DRY | 1u << ssrz::MAPPING, 16);
  w.pc(0, 2).pc(0, 2).pc(1, 8).pc(1, 2, 1, 5).mask(1, 1).pc(0, 2, 1, 5);
  w.flag(false);
  w.pc(1, 2).pc(0, 2).u(20, 6).pc(1, 8);
  w.pc(1, 2, 1, 5).mask(3, 2).pc(0, 2, 1, 5);
  return w;
}

inline std::vector<BitWriter> standardMeta(const LowRateOptions &o = {}) {
  return {highRateMeta(),
          lowRateMeta(o),
          gridIonoMeta(),
          gridTropoMeta(),
          regIonoMeta(),
          vtecMeta(),
          regTropoMeta({simpleRegion(1)})};
}

/// ZM002 content for a subset of the standard satellites with all values given
/// by simple formulas of the satellite's position `k` in the message:
///   iod = 10 + k, clock = 100 + k, orbit = {k, -k, 2k},
///   code bias = 1000 * k + signal bit, phase raw = 100 * k + signal bit
struct LowRateMessage {
  int iod = 0;
  int time = 0;
  /// presence flags for G01 G05 R02 E03 E11
  std::vector<int> present{1, 1, 1, 1, 1};

  Bytes bytes() const {
    static const int kSys[5] = {0, 0, 1, 2, 2};
    static const int kIodBits[3] = {8, 7, 10};
    BitWriter w = message(2);
    w.u(iod, 2).flag(false).u(time, 10).flag(true).flags(present);
    std::vector<int> sys;
    for (int i = 0; i < 5; ++i)
      if (present[i])
        sys.push_back(kSys[i]);
    long n = sys.size();
    for (long k = 0; k < n; ++k)
      w.u(10 + k, kIodBits[sys[k]]);
    std::vector<long> clock, radial, along, cross;
    for (long k = 0; k < n; ++k) {
      clock.push_back(100 + k);
      radial.push_back(k);
      along.push_back(-k);
      cross.push_back(2 * k);
    }
    if (n)
      w.block(clock).block(radial).block(along).block(cross);
    // code biases: GNSS, then signal, then satellite
    static const std::vector<int> kCode[3] = {
        {G2W, G5Q}, {R2P, R2C}, {E5Q, E7Q}};
    std::vector<long> code;
    for (int s = 0; s < 3; ++s)
      for (int signal : kCode[s])
        for (long k = 0; k < n; ++k)
          if (sys[k] == s)
            code.push_back(1000 * k + signal);
    if (!code.empty())
      w.block(code);
    // phase biases: satellite, then signal
    for (long k = 0; k < n; ++k) {
      std::vector<int> signals{sys[k] == 2 ? int(E1C) : 0};
      signals.insert(signals.end(), kCode[sys[k]].begin(), kCode[sys[k]].end());
      for (int signal : signals)
        w.flag(true).u(100 * k + signal, 16).pc(k % 3, 1);
    }
    return w.bytes();
  }
};

/// ZM013 with one grid of one two-point chain per entry of `grids` (id, iod).
inline Bytes zm013(const std::vector<std::pair<int, int>> &grids) {
  BitWriter w = message(13);
  w.pc(3, 8).pc(grids.size(), 4);
  for (auto [id, iod] : grids) {
    w.pc(id - 1, 4).u(iod, 3).pc(2, 2).u(1, 8).pc(0, 4);
    w.pc(1, 5); // two points
    w.pc(14, 4).rice(9000, 14).rice(1700, 14);
    w.pc(8, 4).rice(100, 8).rice(50, 8);
    w.flag(false).flag(false); // no heights, no predictors
  }
  return w.bytes();
}

/// Decode and require success; returns the message of type T.
template <class T> T decodeOk(ssrz::Decoder &d, const Bytes &payload) {
  ssrz::Result r = d.decode(payload);
  INFO("message " << r.number << ": " << r.error);
  REQUIRE(r.status == ssrz::Result::OK);
  REQUIRE(std::holds_alternative<T>(r.message));
  return std::get<T>(r.message);
}

/// A decoder that has received groups and the standard metadata.
inline ssrz::Decoder readyDecoder(const LowRateOptions &o = {}) {
  ssrz::Decoder d;
  decodeOk<ssrz::GroupsUpdate>(d, zm011(standardGroups(), standardGroups()));
  decodeOk<ssrz::MetadataUpdate>(d, zm012(0, standardMeta(o)));
  return d;
}

/// Expected values of a list, compared with a small tolerance.
struct Near {
  Near(std::initializer_list<double> v) : values(v) {}
  std::vector<double> values;
};

inline bool operator==(const std::vector<double> &actual, const Near &e) {
  if (actual.size() != e.values.size())
    return false;
  for (size_t i = 0; i < actual.size(); ++i)
    if (!(std::fabs(actual[i] - e.values[i]) <= 1e-9))
      return false;
  return true;
}

} // namespace testing
