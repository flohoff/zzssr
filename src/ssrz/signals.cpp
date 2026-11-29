#include "ssrz/signals.hpp"

#include <cstdio>
#include <vector>

namespace ssrz {

std::string signalName(int sys, int bit) {
  // Signal tables indexed by mask bit; "" marks reserved bits. The order is
  // fixed by the SSRZ format and differs from the RINEX or RTCM MSM order.
  static const std::vector<const char *> kTables[] = {
      // GPS
      {"1C", "1P", "1W", "", "",   "2C", "2D", "2S", "2L", "2X",
       "2P", "2W", "",   "", "5I", "5Q", "5X", "1S", "1L", "1X"},
      // GLONASS: bit 2 is 2P and bit 3 is 2C, as in the spec and confirmed
      // against the reference converter (the SSRZ Python demo has the two
      // names swapped)
      {"1C", "1P", "2P", "2C", "4A", "4B", "4X", "6A", "6B", "6X", "3I", "3Q",
       "3X"},
      // Galileo
      {"1A", "1B", "1C", "1X", "1Z", "5I", "5Q", "5X", "7I", "7Q", "7X", "8I",
       "8Q", "8X", "6A", "6B", "6C", "6X", "6Z"},
      // QZSS
      {"1C", "1S", "1L", "2S", "2L", "2X", "5I", "5Q", "5X", "6S", "6L", "6X",
       "1X"},
      // SBAS
      {"1C", "5I", "5Q", "5X"},
      // BeiDou
      {"2I", "2Q", "2X", "6I", "6Q", "6X", "7I", "7Q", "7X", "1D", "1P", "1X",
       "1A", "1N", "5D", "5P", "5X", "7D", "7P", "7Z", "8D", "8P", "8X"},
  };
  if (sys >= 0 && sys <= BDS && bit >= 0 &&
      bit < static_cast<int>(kTables[sys].size()) && *kTables[sys][bit])
    return kTables[sys][bit];
  return "?" + std::to_string(bit);
}

int signalBit(int sys, const std::string &name) {
  for (int bit = 0; bit < 32; ++bit)
    if (signalName(sys, bit) == name)
      return bit;
  return -1;
}

double carrierFrequency(int sys, int bit, int channel) {
  // the first character of the RINEX code is the frequency band
  std::string name = signalName(sys, bit);
  if (name[0] == '?')
    return 0;
  if (sys == GLO) {
    switch (name[0]) {
    case '1':
      return 1602e6 + channel * 0.5625e6; // G1
    case '2':
      return 1246e6 + channel * 0.4375e6; // G2
    case '3':
      return 1202.025e6; // G3
    case '4':
      return 1600.995e6; // G1a
    case '6':
      return 1248.06e6; // G2a
    }
    return 0;
  }
  if (sys == BDS && name[0] == '2')
    return 1561.098e6; // B1-2, "band 2" exists for BeiDou only
  switch (name[0]) {
  case '1':
    return 1575.42e6; // L1, E1, B1C
  case '2':
    return 1227.60e6; // L2
  case '5':
    return 1176.45e6; // L5, E5a, B2a
  case '6':
    return sys == BDS ? 1268.52e6 : 1278.75e6; // B3, E6, L6
  case '7':
    return 1207.14e6; // E5b, B2b
  case '8':
    return 1191.795e6; // E5, B2
  }
  return 0;
}

std::string satName(const SatId &sat) {
  static const char kSystems[] = "GREJSCI";
  char buf[16];
  std::snprintf(buf, sizeof buf, "%c%02d",
                sat.sys >= 0 && sat.sys <= IRN ? kSystems[sat.sys] : '?',
                sat.id);
  return buf;
}

} // namespace ssrz
