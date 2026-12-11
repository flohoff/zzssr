#pragma once
/// \file
/// A reader for the SPARTN messages the converter writes, for tests. It is
/// written from the field tables of the format independently of the encoder, so
/// that a slip in one of them shows up as a mismatch.

#include "spartn/messages.hpp"
#include "ssrz/bits.hpp"

#include <cmath>

namespace spartn_test {

using namespace spartn;

struct Layout {
  unsigned ephemeris, iode;
  unsigned mask[4];
  unsigned biasSmall, biasLarge;
};
inline const Layout &layoutOf(System s) {
  static const Layout kTable[] = {{2, 8, {32, 44, 56, 64}, 6, 11},
                                  {2, 7, {24, 36, 48, 63}, 5, 9},
                                  {3, 10, {36, 45, 54, 64}, 8, 15},
                                  {4, 8, {37, 46, 55, 64}, 8, 15},
                                  {3, 8, {10, 40, 48, 64}, 6, 11}};
  return kTable[static_cast<int>(s)];
}

inline double value(uint64_t code, double minimum, double resolution) {
  return static_cast<double>(code) * resolution + minimum;
}

inline std::vector<int> readSatellites(ssrz::BitReader &r, System s) {
  unsigned selector = static_cast<unsigned>(r.u(2));
  std::vector<int> ids;
  for (unsigned i = 0; i < layoutOf(s).mask[selector]; ++i)
    if (r.u(1))
      ids.push_back(static_cast<int>(i) + 1);
  return ids;
}

inline std::vector<int> readBiasMask(ssrz::BitReader &r, System s) {
  bool large = r.u(1);
  unsigned n = large ? layoutOf(s).biasLarge : layoutOf(s).biasSmall;
  std::vector<int> types;
  for (unsigned i = 0; i < n; ++i)
    if (r.u(1))
      types.push_back(static_cast<int>(i));
  return types;
}

inline Ocb decodeOcb(System system, const std::vector<uint8_t> &payload) {
  ssrz::BitReader r(payload.data(), payload.size());
  const Layout &l = layoutOf(system);
  Ocb m;
  m.system = system;
  m.siou = static_cast<int>(r.u(9));
  m.endOfSet = r.u(1);
  r.u(1);
  bool yaw = r.u(1);
  m.itrf = !r.u(1);
  m.ephemerisType = static_cast<int>(r.u(l.ephemeris));
  for (int id : readSatellites(r, system)) {
    OcbSatellite s;
    s.id = id;
    s.doNotUse = r.u(1);
    if (!s.doNotUse) {
      unsigned flags = static_cast<unsigned>(r.u(3));
      s.orbit = flags >> 2 & 1;
      s.clock = flags >> 1 & 1;
      s.bias = flags & 1;
      s.continuity = static_cast<int>(r.u(3));
      if (s.orbit) {
        s.iode = static_cast<int>(r.u(l.iode));
        s.radial = value(r.u(14), -16.382, 0.002);
        s.along = value(r.u(14), -16.382, 0.002);
        s.cross = value(r.u(14), -16.382, 0.002);
        if (yaw)
          r.u(6);
      }
      if (s.clock) {
        s.iodeContinuity = static_cast<int>(r.u(3));
        s.clockCorrection = value(r.u(14), -16.382, 0.002);
        s.ure = static_cast<int>(r.u(3));
      }
      if (s.bias) {
        for (int type : readBiasMask(r, system)) {
          PhaseBias b;
          b.type = type;
          b.fixed = r.u(1);
          b.continuity = static_cast<int>(r.u(3));
          b.value = value(r.u(14), -16.382, 0.002);
          s.phase.push_back(b);
        }
        for (int type : readBiasMask(r, system))
          s.code.push_back({type, value(r.u(11), -20.46, 0.02)});
      }
    }
    m.satellites.push_back(s);
  }
  return m;
}

inline Gad decodeGad(const std::vector<uint8_t> &payload) {
  ssrz::BitReader r(payload.data(), payload.size());
  Gad m;
  m.siou = static_cast<int>(r.u(9));
  m.aiou = static_cast<int>(r.u(4));
  r.u(1);
  int count = static_cast<int>(r.u(5)) + 1;
  for (int i = 0; i < count; ++i) {
    Area a;
    a.id = static_cast<int>(r.u(8));
    a.latitude = value(r.u(11), -90, 0.1);
    a.longitude = value(r.u(12), -180, 0.1);
    a.latitudeCount = static_cast<int>(r.u(3)) + 1;
    a.longitudeCount = static_cast<int>(r.u(3)) + 1;
    a.latitudeSpacing = value(r.u(5), 0.1, 0.1);
    a.longitudeSpacing = value(r.u(5), 0.1, 0.1);
    m.areas.push_back(a);
  }
  return m;
}

inline Hpac decodeHpac(System system, const std::vector<uint8_t> &payload) {
  ssrz::BitReader r(payload.data(), payload.size());
  Hpac m;
  m.system = system;
  m.siou = static_cast<int>(r.u(9));
  m.aiou = static_cast<int>(r.u(4));
  r.u(1);
  int count = static_cast<int>(r.u(5)) + 1;
  for (int i = 0; i < count; ++i) {
    HpacArea a;
    a.id = static_cast<int>(r.u(8));
    a.nodes = static_cast<int>(r.u(7));
    unsigned tropo = static_cast<unsigned>(r.u(2));
    unsigned iono = static_cast<unsigned>(r.u(2));
    if (tropo) {
      Troposphere t;
      unsigned type = static_cast<unsigned>(r.u(3));
      t.quality = static_cast<int>(r.u(3));
      t.averageHydrostatic = value(r.u(8), 2.3 - 0.508, 0.004);
      bool large = r.u(1);
      t.constant =
          large ? value(r.u(9), -0.768, 0.004) : value(r.u(7), 0.0, 0.004);
      if (type == 1) {
        t.gradient = true;
        t.gradientLat =
            large ? value(r.u(9), -0.255, 0.001) : value(r.u(7), -0.063, 0.001);
        t.gradientLon =
            large ? value(r.u(9), -0.255, 0.001) : value(r.u(7), -0.063, 0.001);
      }
      if (tropo == 2) {
        bool wide = r.u(1);
        for (int n = 0; n < a.nodes; ++n) {
          uint64_t c = r.u(wide ? 8 : 6);
          bool invalid = c == (wide ? 0xFFu : 0x3Fu);
          t.residual.push_back(invalid ? NAN
                               : wide  ? value(c, -0.508, 0.004)
                                       : value(c, -0.124, 0.004));
        }
      }
      a.troposphere = t;
    }
    if (iono) {
      std::vector<IonosphereSatellite> sats;
      unsigned type = static_cast<unsigned>(r.u(3));
      for (int id : readSatellites(r, system)) {
        IonosphereSatellite s;
        s.id = id;
        s.quality = static_cast<int>(r.u(4));
        bool large = r.u(1);
        s.constant = large ? value(r.u(14), -327.64, 0.04)
                           : value(r.u(12), -81.88, 0.04);
        if (type == 1) {
          s.gradient = true;
          s.gradientLat = large ? value(r.u(14), -65.528, 0.008)
                                : value(r.u(12), -16.376, 0.008);
          s.gradientLon = large ? value(r.u(14), -65.528, 0.008)
                                : value(r.u(12), -16.376, 0.008);
        }
        if (iono == 2) {
          static const unsigned kBits[4] = {4, 7, 10, 14};
          static const double kRange[4] = {0.28, 2.52, 20.44, 327.64};
          unsigned size = static_cast<unsigned>(r.u(2));
          for (int n = 0; n < a.nodes; ++n) {
            uint64_t c = r.u(kBits[size]);
            bool invalid = c == (1ull << kBits[size]) - 1;
            s.residual.push_back(invalid ? NAN : value(c, -kRange[size], 0.04));
          }
        }
        sats.push_back(s);
      }
      a.ionosphere = sats;
    }
    m.areas.push_back(a);
  }
  return m;
}

} // namespace spartn_test
