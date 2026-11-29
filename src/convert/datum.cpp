#include "convert/datum.hpp"

#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>

namespace convert {

double decimalYear(const gnss::GpsTime &t) {
  // days since 1 January 2000, which is 7300 days after the GPS epoch
  double days = (static_cast<double>(t.sec) + t.frac) / 86400 - 7300;
  auto length = [](int y) {
    return (y % 4 == 0 && (y % 100 != 0 || y % 400 == 0)) ? 366 : 365;
  };
  int year = 2000;
  while (days < 0)
    days += length(--year);
  while (days >= length(year))
    days -= length(year++);
  return year + days / length(year);
}

gnss::Vec3 DatumTransform::apply(const gnss::Vec3 &x,
                                 const gnss::GpsTime &t) const {
  using gnss::operator+;
  using gnss::operator*;
  double dt = decimalYear(t) - epoch;
  gnss::Vec3 translation = 0.01 * (shift + dt * shiftRate);
  double toRadians = gnss::kPi / 180 / 3600 / 1000;
  gnss::Vec3 r = toRadians * (rotation + dt * rotationRate);
  double s = 1e-8 * (scale + dt * scaleRate);
  // small angle rotation of the position vector: x + r x x
  return x + gnss::cross(r, x) + s * x + translation;
}

DatumTransform DatumTransform::inverse() const {
  using gnss::operator*;
  DatumTransform i = *this;
  std::swap(i.from, i.to);
  i.shift = -1.0 * shift;
  i.shiftRate = -1.0 * shiftRate;
  i.rotation = -1.0 * rotation;
  i.rotationRate = -1.0 * rotationRate;
  i.scale = -scale;
  i.scaleRate = -scaleRate;
  return i;
}

std::vector<DatumTransform> parseDatumFile(std::istream &in) {
  std::vector<DatumTransform> all;
  for (std::string line; std::getline(in, line);) {
    size_t start = line.find_first_not_of(" \t\r");
    if (start == std::string::npos || line[start] == '#')
      continue;
    std::map<std::string, std::string> fields;
    std::istringstream words(line);
    for (std::string word; words >> word;) {
      size_t eq = word.find('=');
      if (eq == std::string::npos)
        throw std::runtime_error("datum definition: no value in " + word);
      fields[word.substr(0, eq)] = word.substr(eq + 1);
    }
    auto text = [&](const char *key) {
      auto it = fields.find(key);
      if (it == fields.end() || it->second.empty())
        throw std::runtime_error(std::string("datum definition: missing ") +
                                 key);
      return it->second;
    };
    auto number = [&](const char *key) {
      std::string v = text(key);
      size_t used = 0;
      double d = 0;
      try {
        d = std::stod(v, &used);
      } catch (const std::exception &) {
      }
      if (used != v.size())
        throw std::runtime_error("datum definition: bad number " + v);
      return d;
    };
    DatumTransform t;
    t.from = text("FROM");
    t.to = text("TO");
    t.epoch = number("T0");
    t.shift = {number("DX"), number("DY"), number("DZ")};
    t.rotation = {number("RX"), number("RY"), number("RZ")};
    t.scale = number("S");
    t.shiftRate = {number("DXDOT"), number("DYDOT"), number("DZDOT")};
    t.rotationRate = {number("RXDOT"), number("RYDOT"), number("RZDOT")};
    t.scaleRate = number("SDOT");
    all.push_back(t);
  }
  return all;
}

std::optional<DatumTransform> findDatum(const std::vector<DatumTransform> &all,
                                        const std::string &from,
                                        const std::string &to) {
  if (from == to) {
    DatumTransform identity;
    identity.from = from;
    identity.to = to;
    return identity;
  }
  for (const DatumTransform &t : all) {
    if (t.from == from && t.to == to)
      return t;
    if (t.from == to && t.to == from)
      return t.inverse();
  }
  return std::nullopt;
}

} // namespace convert
