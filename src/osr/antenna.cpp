#include "osr/antenna.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <stdexcept>

namespace osr {

namespace {

/// A GPS time far in the past or future for open validity periods.
constexpr int64_t kForever = int64_t{1} << 40;

/// "VALID FROM" / "VALID UNTIL": year month day hour minute second.
gnss::GpsTime date(const std::string &line) {
  std::istringstream in(line.substr(0, 43));
  int year = 0, month = 0, day = 0, hour = 0, minute = 0;
  double second = 0;
  in >> year >> month >> day >> hour >> minute >> second;
  // days since the GPS epoch from the civil date (Howard Hinnant's algorithm)
  int y = year - (month <= 2);
  int era = y / 400;
  int yoe = y - era * 400;
  int doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
  int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  int64_t days = era * int64_t{146097} + doe - 723125; // 1980-01-06
  return gnss::GpsTime{days * 86400 + hour * 3600 + minute * 60, 0}.plus(
      second);
}

int system(char letter) {
  switch (letter) {
  case 'G':
    return ssrz::GPS;
  case 'R':
    return ssrz::GLO;
  case 'E':
    return ssrz::GAL;
  case 'J':
    return ssrz::QZS;
  case 'C':
    return ssrz::BDS;
  }
  return -1;
}

} // namespace

void SatelliteAntennas::read(std::istream &in) {
  // ANTEX is a fixed column format with the record label from column 61
  SatelliteAntenna antenna;
  ssrz::SatId sat{-1, 0};
  AntennaFrequency *frequency = nullptr;
  bool inAntenna = false;
  for (std::string line; std::getline(in, line);) {
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    std::string label = line.size() > 60 ? line.substr(60) : "";
    label.erase(label.find_last_not_of(' ') + 1);
    if (label == "START OF ANTENNA") {
      antenna = SatelliteAntenna{};
      antenna.from = {-kForever, 0};
      antenna.until = {kForever, 0};
      sat = {-1, 0};
      frequency = nullptr;
      inAntenna = true;
    } else if (!inAntenna) {
      continue;
    } else if (label == "TYPE / SERIAL NO") {
      // satellites carry their PRN ("G05") in columns 21-23; receiver antennas
      // leave this blank or put a serial number there
      std::string id = line.substr(20, 3);
      int number = std::atoi(id.c_str() + 1);
      if (system(id[0]) >= 0 && number > 0 &&
          line.substr(23, 17) == std::string(17, ' '))
        sat = {system(id[0]), number};
    } else if (label == "VALID FROM") {
      antenna.from = date(line);
    } else if (label == "VALID UNTIL") {
      antenna.until = date(line);
    } else if (label == "ZEN1 / ZEN2 / DZEN") {
      double second;
      std::istringstream(line.substr(0, 60)) >> antenna.firstAngle >> second >>
          antenna.angleStep;
    } else if (label == "START OF FREQUENCY") {
      int band = std::atoi(line.substr(4, 2).c_str());
      frequency = &antenna.frequencies[band];
    } else if (label == "END OF FREQUENCY") {
      frequency = nullptr;
    } else if (label == "NORTH / EAST / UP" && frequency) {
      // for satellites the three values are x, y, z in the body frame [mm]
      std::istringstream values(line.substr(0, 60));
      for (double &v : frequency->offset) {
        values >> v;
        v /= 1000;
      }
    } else if (frequency && line.compare(0, 8, "   NOAZI") == 0) {
      std::istringstream values(line.substr(8));
      for (double v; values >> v;)
        frequency->variation.push_back(v / 1000);
    } else if (label == "END OF ANTENNA") {
      if (sat.sys >= 0)
        antennas_[sat].push_back(antenna);
      inAntenna = false;
    }
  }
  if (antennas_.empty())
    throw std::runtime_error("ANTEX: no satellite antennas found");
}

const SatelliteAntenna *SatelliteAntennas::find(const ssrz::SatId &sat,
                                                const gnss::GpsTime &t) const {
  auto list = antennas_.find(sat);
  if (list == antennas_.end())
    return nullptr;
  for (const SatelliteAntenna &a : list->second)
    if (a.from <= t && t <= a.until)
      return &a;
  return nullptr;
}

double SatelliteAntennas::phaseCorrection(const ssrz::SatId &sat, int band,
                                          const gnss::Vec3 &toReceiver,
                                          const gnss::Vec3 (&axes)[3],
                                          const gnss::GpsTime &t) const {
  const SatelliteAntenna *a = find(sat, t);
  if (!a)
    return 0;
  auto f = a->frequencies.find(band);
  auto reference = a->frequencies.find(1);
  if (f == a->frequencies.end() || reference == a->frequencies.end())
    return 0;

  // offset relative to the reference frequency, projected onto the line of
  // sight: a phase centre closer to the receiver shortens the range
  double correction = 0;
  for (int i = 0; i < 3; ++i)
    correction -= (f->second.offset[i] - reference->second.offset[i]) *
                  gnss::dot(axes[i], toReceiver);

  // variation at the nadir angle, interpolated between the tabulated values
  const std::vector<double> &v = f->second.variation;
  if (v.empty())
    return correction;
  double nadir = gnss::degrees(std::acos(
      std::fmax(-1.0, std::fmin(1.0, gnss::dot(axes[2], toReceiver)))));
  double position = std::clamp((nadir - a->firstAngle) / a->angleStep, 0.0,
                               static_cast<double>(v.size() - 1));
  size_t i =
      std::min(static_cast<size_t>(position), v.size() > 1 ? v.size() - 2 : 0);
  double w = position - i;
  double value = v.size() > 1 ? (1 - w) * v[i] + w * v[i + 1] : v[0];
  return correction + value;
}

size_t SatelliteAntennas::size() const {
  size_t n = 0;
  for (const auto &[sat, list] : antennas_)
    n += list.size();
  return n;
}

} // namespace osr
