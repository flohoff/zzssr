/// Solid Earth tide and phase wind-up.

#include "osr/site.hpp"
#include "support_eph.hpp"

using namespace testing;
using Catch::Approx;
using gnss::radians;
using gnss::Vec3;

namespace {
/// 50 N, 10 E, 200 m
const Vec3 kStation{4045583.0098, 713345.4373, 4862942.2466};
} // namespace

TEST_CASE("solid Earth tide matches the reference", "[site][tide]") {
  // displacement reported for this station at GPS week 2447, second 59630
  Vec3 d = osr::solidEarthTide(kStation, at(59630));
  CHECK(d[0] == Approx(-0.0304).margin(2e-3));
  CHECK(d[1] == Approx(-0.0017).margin(2e-3));
  CHECK(d[2] == Approx(-0.0502).margin(2e-3));
}

TEST_CASE("solid Earth tide size and period", "[site][tide]") {
  double largest = 0;
  for (int hour = 0; hour < 48; ++hour) {
    Vec3 d = osr::solidEarthTide(kStation, at(hour * 3600.0));
    double n = gnss::norm(d);
    CHECK(n < 0.5);
    largest = std::max(largest, n);
  }
  CHECK(largest > 0.05);
}

TEST_CASE("wind-up is a fraction of a cycle", "[site][windup]") {
  Vec3 satellite{2.0e7, 3e6, 1.7e7};
  for (double angle = 0; angle < 360; angle += 15) {
    double a = radians(angle);
    Vec3 velocity{-3000 * std::sin(a), 1000, 3000 * std::cos(a)};
    double w = osr::phaseWindup(satellite, velocity, kStation);
    CHECK(std::fabs(w) <= 0.5);
  }
}

TEST_CASE("wind-up follows the satellite's rotation", "[site][windup]") {
  // Satellite straight above a station on the equator. Turning its velocity
  // (and with it the antenna) by an angle changes the phase by that angle.
  Vec3 station{6378137.0, 0, 0}, satellite{26e6, 0, 0};
  auto at_ = [&](double heading) {
    double a = radians(heading);
    // velocity in the inertial frame; remove the frame's rotation
    Vec3 v{0, 3000 * std::sin(a) - gnss::kEarthRotation * 26e6,
           3000 * std::cos(a)};
    return osr::phaseWindup(satellite, v, station);
  };
  double previous = at_(0);
  double total = 0;
  for (int heading = 10; heading <= 360; heading += 10) {
    double now = osr::unwrapCycles(at_(heading), previous);
    CHECK(std::fabs(std::fabs(now - previous) - 1.0 / 36) < 1e-9);
    total += now - previous;
    previous = now;
  }
  CHECK(std::fabs(total) == Approx(1));
}

TEST_CASE("unwrapping cycles", "[site][windup]") {
  CHECK(osr::unwrapCycles(0.4, 0.45) == Approx(0.4));
  CHECK(osr::unwrapCycles(-0.45, 0.45) == Approx(0.55));
  CHECK(osr::unwrapCycles(0.45, -0.45) == Approx(-0.55));
  CHECK(osr::unwrapCycles(0.1, 7.9) == Approx(8.1));
}
