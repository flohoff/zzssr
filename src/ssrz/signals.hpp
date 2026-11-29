#pragma once
#include "ssrz/types.hpp"

#include <string>

namespace ssrz {

/// RINEX observation code (band and attribute, e.g. "1C") of bit `bit` in the
/// signal mask of GNSS `sys`; "?<bit>" for reserved or unknown entries.
std::string signalName(int sys, int bit);

/// RINEX style satellite name such as "G05"; the number is the SSRZ satellite
/// ID (for QZSS and SBAS not the PRN).
std::string satName(const SatId &sat);

/// Bit number of the signal with RINEX code `name` in GNSS `sys`, or -1.
int signalBit(int sys, const std::string &name);

/// Carrier frequency of a signal [Hz], 0 if unknown.
/// \param channel  GLONASS frequency channel of the satellite; its FDMA
///                 signals differ from satellite to satellite
double carrierFrequency(int sys, int bit, int channel = 0);

} // namespace ssrz
