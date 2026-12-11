#include "spartn/messages.hpp"
#include "spartn/bit_writer.hpp"

#include <algorithm>
#include <cmath>

namespace spartn {

namespace {

/// A field with a range and a resolution: value = code * resolution + minimum.
struct Field {
  unsigned bits;
  double minimum, resolution;
  /// Highest code that means a value; the ones above are reserved for special
  /// meanings such as "invalid".
  uint64_t last;
  uint64_t code(double value) const {
    double c = std::round((value - minimum) / resolution);
    return static_cast<uint64_t>(std::clamp(c, 0.0, static_cast<double>(last)));
  }
  bool fits(double value) const {
    double c = std::round((value - minimum) / resolution);
    return c >= 0 && c <= static_cast<double>(last);
  }
  void put(BitWriter &w, double value) const { w.put(code(value), bits); }
};

constexpr Field kCorrection{14, -16.382, 0.002, 16382}; // SF020
constexpr Field kCodeBias{11, -20.46, 0.02, 2046};      // SF029

// the constants are offset by 0.252 m: 0 .. 0.504 m small, -0.768 .. 1.272 m
// large
constexpr Field kTropoConstantSmall{7, 0.0, 0.004, 126};    // SF045
constexpr Field kTropoConstantLarge{9, -0.768, 0.004, 510}; // SF048
constexpr Field kTropoGradientSmall{7, -0.063, 0.001, 126}; // SF046
constexpr Field kTropoGradientLarge{9, -0.255, 0.001, 510}; // SF049
constexpr Field kTropoAverage{8, 2.3 - 0.508, 0.004, 254};  // SF043
constexpr Field kTropoResidualSmall{6, -0.124, 0.004, 62};  // SF052
constexpr Field kTropoResidualLarge{8, -0.508, 0.004, 254}; // SF053

constexpr Field kIonoConstantSmall{12, -81.88, 0.04, 4094};    // SF057
constexpr Field kIonoConstantLarge{14, -327.64, 0.04, 16382};  // SF060
constexpr Field kIonoGradientSmall{12, -16.376, 0.008, 4094};  // SF058
constexpr Field kIonoGradientLarge{14, -65.528, 0.008, 16382}; // SF061
/// Residual sizes 0..3 (SF064 to SF067); the highest code is "invalid".
constexpr Field kIonoResidual[4] = {{4, -0.28, 0.04, 14},
                                    {7, -2.52, 0.04, 126},
                                    {10, -20.44, 0.04, 1022},
                                    {14, -327.64, 0.04, 16382}};

/// How a constellation's fields are sized.
struct Layout {
  unsigned ephemerisTypeBits;
  unsigned iodeBits;
  /// Satellite mask: bits of the size selector 0..3
  unsigned maskBits[4];
  /// Bias masks: the size without and with the extension bit.
  unsigned biasBitsSmall, biasBitsLarge;
  int signals; ///< signal types in the bias masks
};

const Layout &layout(System s) {
  static const Layout kLayouts[] = {
      {2, 8, {32, 44, 56, 64}, 6, 11, 4},  // GPS
      {2, 7, {24, 36, 48, 63}, 5, 9, 2},   // GLONASS
      {3, 10, {36, 45, 54, 64}, 8, 15, 5}, // Galileo
      {4, 8, {37, 46, 55, 64}, 8, 15, 7},  // BeiDou
      {3, 8, {10, 40, 48, 64}, 6, 11, 3},  // QZSS
  };
  return kLayouts[static_cast<int>(s)];
}

/// A satellite mask: two bits for the size, then one bit per satellite number,
/// the first bit standing for number 1. Satellite numbers are ascending.
template <class Satellites, class Id>
void putSatelliteMask(BitWriter &w, System system, const Satellites &sats,
                      Id id) {
  const Layout &l = layout(system);
  int highest = 0;
  for (const auto &s : sats)
    highest = std::max(highest, id(s));
  unsigned selector = 0;
  while (selector < 3 && static_cast<int>(l.maskBits[selector]) < highest)
    ++selector;
  w.put(selector, 2);
  std::vector<bool> present(l.maskBits[selector]);
  for (const auto &s : sats)
    if (id(s) >= 1 && id(s) <= static_cast<int>(present.size()))
      present[id(s) - 1] = true;
  for (bool p : present)
    w.flag(p);
}

/// A bias mask: one bit for the size, then one bit per signal type.
template <class Biases>
void putBiasMask(BitWriter &w, const Layout &l, const Biases &biases) {
  int highest = -1;
  for (const auto &b : biases)
    highest = std::max(highest, b.type);
  bool large = highest >= static_cast<int>(l.biasBitsSmall);
  w.flag(large);
  std::vector<bool> present(large ? l.biasBitsLarge : l.biasBitsSmall);
  for (const auto &b : biases)
    present[b.type] = true;
  for (bool p : present)
    w.flag(p);
}

} // namespace

int signalTypes(System system) { return layout(system).signals; }

int continuityTime(int indicator) {
  static const int kSeconds[8] = {0, 1, 5, 10, 30, 60, 120, 320};
  return kSeconds[std::clamp(indicator, 0, 7)];
}

int continuityIndicator(double seconds) {
  int indicator = 0;
  for (int i = 1; i < 8; ++i)
    if (seconds >= continuityTime(i))
      indicator = i;
  return indicator;
}

bool correctionFits(double metres) { return kCorrection.fits(metres); }
bool codeBiasFits(double metres) { return kCodeBias.fits(metres); }

std::vector<uint8_t> encode(const Ocb &m) {
  const Layout &l = layout(m.system);
  BitWriter w;
  w.put(m.siou, 9);
  w.flag(m.endOfSet);
  w.put(0, 1);   // reserved
  w.flag(false); // no yaw angles
  w.flag(!m.itrf);
  w.put(m.ephemerisType, l.ephemerisTypeBits);
  putSatelliteMask(w, m.system, m.satellites,
                   [](const OcbSatellite &s) { return s.id; });
  for (const OcbSatellite &s : m.satellites) {
    w.flag(s.doNotUse);
    if (s.doNotUse)
      continue;
    w.put(s.orbit << 2 | s.clock << 1 | s.bias, 3);
    w.put(s.continuity, 3);
    if (s.orbit) {
      w.put(s.iode, l.iodeBits);
      kCorrection.put(w, s.radial);
      kCorrection.put(w, s.along);
      kCorrection.put(w, s.cross);
    }
    if (s.clock) {
      w.put(s.iodeContinuity, 3);
      kCorrection.put(w, s.clockCorrection);
      w.put(s.ure, 3);
    }
    if (s.bias) {
      // the values follow the mask, so they go in the order of the types
      auto phase = s.phase;
      std::sort(phase.begin(), phase.end(),
                [](const PhaseBias &a, const PhaseBias &b) {
                  return a.type < b.type;
                });
      auto code = s.code;
      std::sort(
          code.begin(), code.end(),
          [](const CodeBias &a, const CodeBias &b) { return a.type < b.type; });
      putBiasMask(w, l, phase);
      for (const PhaseBias &b : phase) {
        w.flag(b.fixed);
        w.put(b.continuity, 3);
        kCorrection.put(w, b.value);
      }
      putBiasMask(w, l, code);
      for (const CodeBias &b : code)
        kCodeBias.put(w, b.value);
    }
  }
  return w.bytes();
}

std::vector<uint8_t> encode(const Gad &m) {
  BitWriter w;
  w.put(m.siou, 9);
  w.put(m.aiou, 4);
  w.put(0, 1); // reserved
  w.put(m.areas.size() - 1, 5);
  for (const Area &a : m.areas) {
    w.put(a.id, 8);
    w.put(std::llround((a.latitude + 90) / 0.1), 11);
    w.put(std::llround((a.longitude + 180) / 0.1), 12);
    w.put(a.latitudeCount - 1, 3);
    w.put(a.longitudeCount - 1, 3);
    w.put(std::llround(a.latitudeSpacing / 0.1) - 1, 5);
    w.put(std::llround(a.longitudeSpacing / 0.1) - 1, 5);
  }
  return w.bytes();
}

namespace {

/// The residual size (0..3) that holds all values, as a ionosphere field.
int ionosphereSize(const std::vector<double> &residual) {
  for (int size = 0; size < 3; ++size) {
    bool fits = true;
    for (double r : residual)
      fits = fits && (std::isnan(r) || kIonoResidual[size].fits(r));
    if (fits)
      return size;
  }
  return 3;
}

void putTroposphere(BitWriter &w, const Troposphere &t) {
  w.put(t.gradient ? 1 : 0, 3); // polynomial type
  w.put(t.quality, 3);
  kTropoAverage.put(w, t.averageHydrostatic);
  // one size for all coefficients
  bool large = !kTropoConstantSmall.fits(t.constant) ||
               (t.gradient && (!kTropoGradientSmall.fits(t.gradientLat) ||
                               !kTropoGradientSmall.fits(t.gradientLon)));
  w.flag(large);
  (large ? kTropoConstantLarge : kTropoConstantSmall).put(w, t.constant);
  if (t.gradient) {
    const Field &g = large ? kTropoGradientLarge : kTropoGradientSmall;
    g.put(w, t.gradientLat);
    g.put(w, t.gradientLon);
  }
  if (t.residual.empty())
    return;
  bool wide = false;
  for (double r : t.residual)
    wide = wide || (!std::isnan(r) && !kTropoResidualSmall.fits(r));
  w.flag(wide);
  const Field &f = wide ? kTropoResidualLarge : kTropoResidualSmall;
  for (double r : t.residual) {
    if (std::isnan(r))
      w.put(f.last + 1, f.bits); // invalid
    else
      f.put(w, r);
  }
}

void putIonosphere(BitWriter &w, System system,
                   const std::vector<IonosphereSatellite> &sats, bool grid,
                   int nodes) {
  bool gradient = false;
  for (const IonosphereSatellite &s : sats)
    gradient = gradient || s.gradient;
  w.put(gradient ? 1 : 0, 3); // polynomial type, the same for all satellites
  putSatelliteMask(w, system, sats,
                   [](const IonosphereSatellite &s) { return s.id; });
  for (const IonosphereSatellite &s : sats) {
    w.put(s.quality, 4);
    bool large = !kIonoConstantSmall.fits(s.constant) ||
                 (gradient && (!kIonoGradientSmall.fits(s.gradientLat) ||
                               !kIonoGradientSmall.fits(s.gradientLon)));
    w.flag(large);
    (large ? kIonoConstantLarge : kIonoConstantSmall).put(w, s.constant);
    if (gradient) {
      const Field &g = large ? kIonoGradientLarge : kIonoGradientSmall;
      g.put(w, s.gradientLat);
      g.put(w, s.gradientLon);
    }
    if (!grid)
      continue;
    // a satellite without values in a block that has a grid is invalid
    std::vector<double> residual = s.residual;
    if (residual.empty())
      residual.assign(nodes, NAN);
    int size = ionosphereSize(residual);
    w.put(size, 2);
    const Field &f = kIonoResidual[size];
    for (double r : residual) {
      if (std::isnan(r))
        w.put(f.last + 1, f.bits); // invalid
      else
        f.put(w, r);
    }
  }
}

} // namespace

std::vector<uint8_t> encode(const Hpac &m) {
  BitWriter w;
  w.put(m.siou, 9);
  w.put(m.aiou, 4);
  w.put(0, 1); // reserved
  w.put(m.areas.size() - 1, 5);
  for (const HpacArea &a : m.areas) {
    // 0 = nothing, 1 = polynomial only, 2 = polynomial and grid
    auto indicator = [&](bool present, bool grid) {
      return present ? (grid ? 2 : 1) : 0;
    };
    bool tropoGrid = a.troposphere && !a.troposphere->residual.empty();
    bool ionoGrid = false;
    if (a.ionosphere)
      for (const IonosphereSatellite &s : *a.ionosphere)
        ionoGrid = ionoGrid || !s.residual.empty();
    w.put(a.id, 8);
    w.put(a.nodes, 7);
    w.put(indicator(a.troposphere.has_value(), tropoGrid), 2);
    w.put(indicator(a.ionosphere.has_value(), ionoGrid), 2);
    if (a.troposphere)
      putTroposphere(w, *a.troposphere);
    if (a.ionosphere)
      putIonosphere(w, m.system, *a.ionosphere, ionoGrid, a.nodes);
  }
  return w.bytes();
}

} // namespace spartn
