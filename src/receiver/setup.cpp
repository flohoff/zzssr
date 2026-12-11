#include "receiver/setup.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>

namespace receiver {

using zzssr::ReceiverInfo;
using zzssr::Severity;

namespace {
/// Longest text line of interest; VERSIONA is about 150 characters.
constexpr size_t kMaxLine = 300;
/// Largest UBX-MON-VER payload accepted.
constexpr size_t kMaxPayload = 1000;

/// The comma separated fields after the header of a Unicore log, without
/// quotes: `#NAME,header...;"a","b"*crc`.
std::vector<std::string> logFields(const std::string &text) {
  std::vector<std::string> fields;
  size_t from = text.find(';');
  size_t end = text.rfind('*');
  if (from == std::string::npos || end == std::string::npos || end < from)
    return fields;
  std::string current;
  for (size_t i = from + 1; i < end; ++i) {
    if (text[i] == ',') {
      fields.push_back(current);
      current.clear();
    } else if (text[i] != '"') {
      current += text[i];
    }
  }
  fields.push_back(current);
  return fields;
}

/// The comma separated fields of an NMEA style sentence, the "$..." header
/// included; empty if the checksum is wrong.
std::vector<std::string> sentenceFields(const std::string &text) {
  size_t star = text.rfind('*');
  if (star == std::string::npos || star + 3 > text.size())
    return {};
  unsigned sum = 0;
  for (size_t i = 1; i < star; ++i)
    sum ^= static_cast<unsigned char>(text[i]);
  if (std::strtoul(text.substr(star + 1, 2).c_str(), nullptr, 16) != sum)
    return {};
  std::vector<std::string> fields(1);
  for (size_t i = 0; i < star; ++i) {
    if (text[i] == ',')
      fields.emplace_back();
    else
      fields.back() += text[i];
  }
  return fields;
}

/// A NUL padded string of a UBX payload.
std::string padded(const std::vector<uint8_t> &data, size_t from, size_t size) {
  std::string s;
  for (size_t i = from; i < from + size && i < data.size() && data[i]; ++i)
    if (data[i] >= 0x20 && data[i] < 0x7f)
      s += static_cast<char>(data[i]);
  return s;
}
/// A UBX frame: B5 62 class id length(2) payload checksum(2).
std::string ubxFrame(uint8_t cls, uint8_t id, const std::string &payload) {
  std::string f{'\xB5',
                '\x62',
                static_cast<char>(cls),
                static_cast<char>(id),
                static_cast<char>(payload.size()),
                static_cast<char>(payload.size() >> 8)};
  f += payload;
  uint8_t a = 0, b = 0;
  for (size_t i = 2; i < f.size(); ++i) {
    a += static_cast<uint8_t>(f[i]);
    b += a;
  }
  f += static_cast<char>(a);
  f += static_cast<char>(b);
  return f;
}

/// Append a configuration item: key and value, little endian.
void item(std::string &payload, uint32_t key, uint32_t value, int bytes) {
  for (int i = 0; i < 4; ++i)
    payload += static_cast<char>(key >> 8 * i);
  for (int i = 0; i < bytes; ++i)
    payload += static_cast<char>(value >> 8 * i);
}
} // namespace

std::string Setup::sentence(const std::string &body) {
  unsigned sum = 0;
  for (char c : body)
    sum ^= static_cast<unsigned char>(c);
  static const char digits[] = "0123456789ABCDEF";
  return "$" + body + "*" + digits[sum >> 4 & 15] + digits[sum & 15];
}

std::vector<std::string>
Setup::unicoreCommands(const zzssr::ReceiverSettings &s) {
  std::vector<std::string> commands;
  if (s.selectSystems) {
    const std::pair<const char *, bool> systems[] = {{"GPS", s.systems.gps},
                                                     {"GLO", s.systems.glonass},
                                                     {"GAL", s.systems.galileo},
                                                     {"BDS", s.systems.beidou},
                                                     {"QZSS", s.systems.qzss}};
    // enable first, so that never all systems are off in between
    for (bool wanted : {true, false})
      for (auto [system, enabled] : systems)
        if (enabled == wanted)
          commands.push_back((enabled ? "UNMASK " : "MASK ") +
                             std::string(system));
  }
  if (s.positionRate > 0) {
    const char *period = s.positionRate == 1    ? "1"
                         : s.positionRate == 2  ? "0.5"
                         : s.positionRate == 5  ? "0.2"
                         : s.positionRate == 10 ? "0.1"
                                                : "0.05";
    // GPGGA and GNGGA are two entries for the same sentence ($GNGGA). Set one
    // and remove the other, in this order, so that GGA never stops.
    commands.push_back("GPGGA " + std::string(period));
    commands.push_back("UNLOG GNGGA");
  }
  return commands;
}

/// CFG-MSGOUT-UBX_RXM_COR_USB and CFG-MSGOUT-UBX_NAV_SIG_USB.
/// CFG-INFMSG flags: error, warning, notice, test and debug messages.
enum InfFlags : uint8_t { kInfAll = 0x1F };

/// UBX-MON-COMMS is sent once in this many navigation solutions.
enum : uint8_t { kMonCommsRate = 5 };

enum UbxOutputKey : uint32_t {
  kRxmCorUsb = 0x209106b9,
  kNavSigUsb = 0x20910348,
  kInfUbxUsb = 0x20920004, // not in the manual, after the I2C..SPI keys
  kMonCommsUsb =
      0x20910352 // likewise: I2C 0x4f, UART1 0x50, UART2 0x51, SPI 0x53
};

/// UBX-CFG-RST: which battery backed data is cleared, and how to reset.
enum UbxReset : uint16_t { kHotStart = 0x0000 };
enum UbxResetMode : uint8_t { kControlledSoftware = 0x01 };

std::string Setup::ubloxReset() {
  // navBbrMask (2 bytes), resetMode, reserved
  std::string payload;
  payload += static_cast<char>(kHotStart & 0xFF);
  payload += static_cast<char>(kHotStart >> 8);
  payload += static_cast<char>(kControlledSoftware);
  payload += '\0';
  return ubxFrame(0x06, 0x04, payload);
}

std::string Setup::ubloxValset(const zzssr::ReceiverSettings &s) {
  // CFG-SIGNAL-<system>_ENA (1 byte), CFG-RATE-MEAS in ms (2 bytes)
  const std::pair<uint32_t, bool> systems[] = {{0x1031001f, s.systems.gps},
                                               {0x10310025, s.systems.glonass},
                                               {0x10310021, s.systems.galileo},
                                               {0x10310022, s.systems.beidou},
                                               {0x10310024, s.systems.qzss}};
  // version 0, layer RAM, two reserved bytes
  std::string payload("\0\1\0\0", 4);
  if (s.selectSystems)
    for (auto [key, enabled] : systems)
      item(payload, key, enabled, 1);
  if (s.positionRate > 0)
    item(payload, 0x30210001, 1000 / s.positionRate, 2);
  // CFG-NMEA-HIGHPREC: 7 instead of 5 decimals of minutes
  item(payload, 0x10930006, 1, 1);
  if (s.spartnDebug) {
    item(payload, kRxmCorUsb, 1, 1);
    item(payload, kNavSigUsb, 1, 1);
    item(payload, kInfUbxUsb, kInfAll, 1);
    item(payload, kMonCommsUsb, kMonCommsRate, 1);
  }
  return ubxFrame(0x06, 0x8A, payload);
}

Setup::Setup(const zzssr::ReceiverSettings &settings, zzssr::Logger &logger,
             Output output)
    : settings_(settings), logger_(logger), output_(std::move(output)) {
  int r = settings.positionRate;
  if (r != 0 && r != 1 && r != 2 && r != 5 && r != 10 && r != 20)
    throw std::runtime_error("position rate must be 1, 2, 5, 10 or 20 Hz");
  const zzssr::GnssSelection &g = settings.systems;
  if (settings.selectSystems &&
      !(g.gps || g.glonass || g.galileo || g.beidou || g.qzss))
    throw std::runtime_error("at least one satellite system is needed");
}

void Setup::note(Severity severity, const std::string &text) {
  if (logger_.wants(severity))
    logger_.log(severity, "receiver", text);
}

void Setup::send(const std::string &line) {
  std::string out = line + "\r\n";
  output_(reinterpret_cast<const uint8_t *>(out.data()), out.size());
}

void Setup::restart(double now) {
  if (!settings_.enabled)
    return;
  started_ = true;
  failures_ = 0;
  detect(now);
}

void Setup::detect(double now) {
  info_ = {};
  info_.setup = ReceiverInfo::Setup::Detecting;
  commands_.clear();
  line_.clear();
  frame_.clear();
  protocol_ = 0;
  probe_ = Probe::Unicore;
  attempts_ = 0;
  probe(now);
}

void Setup::probe(double now) {
  ++attempts_;
  deadline_ = now + kTimeout;
  if (probe_ == Probe::Unicore) {
    note(Severity::Debug, "asking for a Unicore receiver");
    send("VERSIONA");
  } else if (probe_ == Probe::Quectel) {
    note(Severity::Debug, "asking for a Quectel receiver");
    send(sentence("PQTMVERNO"));
  } else {
    note(Severity::Debug, "asking for a u-blox receiver");
    // UBX-MON-VER poll: sync, class, id, length 0, checksum
    static const uint8_t poll[] = {0xB5, 0x62, 0x0A, 0x04, 0, 0, 0x0E, 0x34};
    output_(poll, sizeof poll);
  }
}

void Setup::command(double now) {
  ++attempts_;
  deadline_ = now + kTimeout;
  note(Severity::Debug, "send: " + commands_.front());
  if (dialect_ == Dialect::Ublox) {
    std::string frame = ubloxValset(settings_);
    output_(reinterpret_cast<const uint8_t *>(frame.data()), frame.size());
  } else if (dialect_ == Dialect::Quectel) {
    if (commands_.front() == "PAIR003")
      engineOff_ = true;
    send(sentence(commands_.front()));
  } else {
    send(commands_.front());
  }
}

void Setup::resetUblox(double now) {
  reset_ = true;
  note(Severity::Info, "resetting the receiver before it is used for SPARTN");
  std::string frame = ubloxReset();
  output_(reinterpret_cast<const uint8_t *>(frame.data()), frame.size());
  // it forgets its configuration and needs a moment: identify it again
  commands_.clear();
  info_.setup = ReceiverInfo::Setup::Detecting;
  probe_ = Probe::Ublox;
  attempts_ = 0;
  deadline_ = now + kResetPause;
}

void Setup::later(ReceiverInfo::Setup state, const std::string &why,
                  double now) {
  double pause =
      std::min(kRetry * (1 << std::min(failures_, 8)), kLongestRetry);
  // never leave a module with its GNSS engine switched off
  if (engineOff_) {
    send(sentence("PAIR002"));
    engineOff_ = false;
  }
  // worth a warning once; the repetitions are only noise
  note(failures_ ? Severity::Debug : Severity::Warning, why);
  ++failures_;
  commands_.clear();
  info_.setup = state;
  deadline_ = now + pause;
}

/// The command in flight is settled; continue with the following one.
void Setup::next(double now) {
  commands_.pop_front();
  attempts_ = 0;
  if (commands_.empty() && dialect_ == Dialect::Quectel) {
    // first the queries, then the writes, then saving
    planQuectelWrites();
    if (commands_.empty())
      planQuectelSave();
  }
  if (!commands_.empty()) {
    command(now);
    return;
  }
  info_.setup = ReceiverInfo::Setup::Ready;
  failures_ = 0;
  if (info_.failedCommands)
    note(Severity::Warning, "configured, " +
                                std::to_string(info_.failedCommands) +
                                " settings were not accepted");
  else
    note(Severity::Info, "configured");
}

void Setup::identified(const std::string &vendor, const std::string &model,
                       const std::string &firmware, double now) {
  info_.vendor = vendor;
  info_.model = model;
  info_.firmware = firmware;
  note(Severity::Info,
       "detected " + vendor + " " + model + ", firmware " + firmware);
  attempts_ = 0;
  bool wanted = settings_.selectSystems || settings_.positionRate > 0;
  // these modules also work as base stations; make sure this one is a rover
  if (vendor == "Quectel" && (model == "LC29H(BA)" || model == "LC29H(CA)" ||
                              model == "LC29H(DA)" || model == "LC29H(EA)")) {
    startQuectel(now);
    return;
  }
  if (wanted && vendor == "Unicore") {
    dialect_ = Dialect::Unicore;
    for (std::string &c : unicoreCommands(settings_))
      commands_.push_back(std::move(c));
    info_.setup = ReceiverInfo::Setup::Configuring;
    command(now);
    return;
  }
  if (vendor == "u-blox" && protocol_ >= 27) {
    if (settings_.spartnReset && !reset_ && acceptsSpartn(info_)) {
      resetUblox(now);
      return;
    }
    dialect_ = Dialect::Ublox;
    commands_.push_back("UBX-CFG-VALSET");
    info_.setup = ReceiverInfo::Setup::Configuring;
    command(now);
    return;
  }
  info_.setup = ReceiverInfo::Setup::Ready;
  if (wanted)
    note(Severity::Warning,
         "configuring " + vendor + " receivers is not supported yet");
}

void Setup::line(const std::string &text, double now) {
  if (info_.setup == ReceiverInfo::Setup::Detecting ||
      info_.setup == ReceiverInfo::Setup::Unknown) {
    // $PQTMVERNO,LC29HAANR01A04S,2022/11/04,16:39:48*34
    if (text.rfind("$PQTMVERNO,", 0) == 0) {
      std::vector<std::string> f = sentenceFields(text);
      // the version begins with the module name and its two letter variant
      if (f.size() < 3 || f[1].size() < 7 || f[1] == "ERROR")
        return;
      identified("Quectel", f[1].substr(0, 5) + "(" + f[1].substr(5, 2) + ")",
                 f[1] + " (" + f[2] + ")", now);
      return;
    }
    // #VERSIONA,...;"UM980","R4.10Build13504",...,"2024/04/03"*crc
    if (text.rfind("#VERSIONA,", 0) != 0)
      return;
    std::vector<std::string> f = logFields(text);
    if (f.size() < 2 || f[0].empty())
      return;
    std::string firmware = f[1];
    if (f.size() >= 6 && !f[5].empty())
      firmware += " (" + f[5] + ")";
    identified("Unicore", f[0], firmware, now);
  } else if (info_.setup == ReceiverInfo::Setup::Configuring &&
             dialect_ == Dialect::Quectel) {
    std::vector<std::string> f = sentenceFields(text);
    if (!f.empty())
      quectelReply(f, now);
  } else if (info_.setup == ReceiverInfo::Setup::Configuring &&
             dialect_ == Dialect::Unicore) {
    // $command,<as sent>,response: OK*xx   or   response: PARSING FAILED ...
    std::string head = "$command," + commands_.front() + ",response: ";
    if (text.rfind(head, 0) != 0)
      return;
    std::string answer =
        text.substr(head.size(), text.rfind('*') - head.size());
    if (answer.rfind("OK", 0) == 0) {
      note(Severity::Info, "set: " + commands_.front());
    } else {
      ++info_.failedCommands;
      note(Severity::Warning, "rejected: " + commands_.front() + ": " + answer);
    }
    next(now);
  }
}

void Setup::startQuectel(double now) {
  dialect_ = Dialect::Quectel;
  writes_.clear();
  fastRate_ = false;
  engineOff_ = false;
  commands_.push_back("PQTMCFGRCVRMODE,R");
  if (settings_.selectSystems)
    commands_.push_back("PQTMCFGCNST,R");
  if (settings_.positionRate > 10) {
    ++info_.failedCommands;
    note(Severity::Warning, "this module supports at most 10 Hz");
  } else if (settings_.positionRate > 0) {
    commands_.push_back("PQTMCFGFIXRATE,R");
  }
  info_.setup = ReceiverInfo::Setup::Configuring;
  command(now);
}

void Setup::planQuectelWrites() {
  if (writes_.empty())
    return;
  std::vector<std::string> writes;
  writes.swap(writes_);
  // asking again for what was refused would be pointless
  for (auto w = writes.begin(); w != writes.end();) {
    if (refused_.count(*w)) {
      ++info_.failedCommands;
      note(Severity::Warning, "refused before, not sent again: " + *w);
      w = writes.erase(w);
    } else {
      ++w;
    }
  }
  if (writes.empty())
    return;
  if (saved_) {
    ++info_.failedCommands;
    note(Severity::Warning, "the saved settings are not in effect; not saving "
                            "again, please power cycle the module");
    return;
  }
  accepted_ = 0;
  for (std::string &w : writes)
    commands_.push_back(std::move(w));
}

/// After the writes: save what the module took, and restart it.
void Setup::planQuectelSave() {
  if (!accepted_)
    return;
  accepted_ = 0;
  saved_ = true;
  note(Severity::Info, "saving the settings in the module, which offers no "
                       "temporary ones, and restarting it");
  if (fastRate_) {
    commands_.push_back("PAIR382,1"); // keep listening while the engine is off
    commands_.push_back("PAIR003");
  }
  commands_.push_back("PQTMSAVEPAR");
  if (fastRate_)
    commands_.push_back("PAIR002");
  commands_.push_back("PAIR023"); // reboot
}

/// An answer to the command in flight:
///     $PAIR001,<id>,<result>
///     $<command>,OK[,values]        $<command>,ERROR,<code>
void Setup::quectelReply(const std::vector<std::string> &f, double now) {
  const std::string sent = commands_.front();
  std::string head = sent.substr(0, sent.find(','));
  bool accepted;
  if (head.rfind("PAIR", 0) == 0) {
    if (f.size() < 3 || f[0] != "$PAIR001" || "PAIR" + f[1] != head)
      return;
    if (f[2] == "1") { // still working on it
      deadline_ = now + kTimeout;
      return;
    }
    accepted = f[2] == "0";
  } else {
    if (f.size() < 2 || f[0] != "$" + head)
      return;
    accepted = f[1] == "OK";
    bool query = sent == head + ",R";
    // a late answer to a write must not pass for the answer to a query
    if (query && accepted && f.size() < 3)
      return;
    if (query && accepted && head == "PQTMCFGRCVRMODE") {
      if (f[2] != "1") { // 2 = base station: no NMEA, RTCM output
        note(Severity::Info, "the module is not in rover mode");
        writes_.push_back("PQTMCFGRCVRMODE,W,1");
      }
    } else if (query && accepted && head == "PQTMCFGCNST") {
      if (f.size() < 8)
        return;
      const zzssr::GnssSelection &g = settings_.systems;
      const bool wanted[] = {g.gps, g.glonass, g.galileo, g.beidou, g.qzss};
      std::string values;
      bool differs = false;
      for (int i = 0; i < 5; ++i) {
        std::string v = wanted[i] ? "1" : "0";
        differs = differs || f[2 + i] != v;
        values += "," + v;
      }
      if (differs) // NavIC, the last value, stays as it is
        writes_.push_back("PQTMCFGCNST,W" + values + "," + f[7]);
      else
        note(Severity::Info, "satellite systems are already as requested");
    } else if (query && accepted && head == "PQTMCFGFIXRATE") {
      std::string interval = std::to_string(1000 / settings_.positionRate);
      fastRate_ = settings_.positionRate > 1 || std::atoi(f[2].c_str()) < 1000;
      if (f[2] != interval)
        writes_.push_back("PQTMCFGFIXRATE,W," + interval);
      else
        note(Severity::Info, "position rate is already as requested");
    }
  }
  bool write = sent.find(",W,") != std::string::npos;
  if (accepted) {
    if (write)
      ++accepted_;
    if (sent.back() != 'R')
      note(Severity::Info, "set: " + sent);
    if (sent == "PAIR002")
      engineOff_ = false;
  } else {
    ++info_.failedCommands;
    std::string why = "rejected: " + sent;
    if (sent == "PAIR023")
      why = "restart refused: power cycle the module to apply the settings";
    if (write)
      refused_.insert(sent);
    if (write && head == "PQTMCFGCNST")
      why += " (the module takes only certain combinations of systems)";
    note(Severity::Warning, why);
  }
  next(now);
}

/// Look at the assembled UBX frame: B5 62 class id length(2) payload ck(2).
void Setup::ubx(double now) {
  size_t length = frame_[4] | frame_[5] << 8;
  if (frame_.size() < 8 + length)
    return;
  uint8_t a = 0, b = 0;
  for (size_t i = 2; i < 6 + length; ++i) {
    a += frame_[i];
    b += a;
  }
  bool valid = a == frame_[6 + length] && b == frame_[7 + length];
  uint8_t cls = frame_[2], id = frame_[3];
  std::vector<uint8_t> payload(frame_.begin() + 6, frame_.begin() + 6 + length);
  frame_.clear();
  if (!valid)
    return;
  // UBX-ACK-ACK (1) or -NAK (0) of UBX-CFG-VALSET (06 8A)
  if (cls == 0x05 && (id == 0 || id == 1) && length == 2 &&
      payload[0] == 0x06 && payload[1] == 0x8A) {
    if (info_.setup != ReceiverInfo::Setup::Configuring ||
        dialect_ != Dialect::Ublox)
      return;
    if (id == 1) {
      note(Severity::Info, "set: " + commands_.front());
    } else {
      ++info_.failedCommands;
      note(Severity::Warning, "rejected: " + commands_.front());
    }
    next(now);
    return;
  }
  if (cls != 0x0A || id != 0x04 || length < 40 ||
      (info_.setup != ReceiverInfo::Setup::Detecting &&
       info_.setup != ReceiverInfo::Setup::Unknown))
    return;
  // software version, hardware version, then extensions of 30 characters
  std::string software = padded(payload, 0, 30),
              model = "receiver (hardware " + padded(payload, 30, 10) + ")";
  for (size_t at = 40; at + 30 <= payload.size(); at += 30) {
    std::string extension = padded(payload, at, 30);
    if (extension.rfind("MOD=", 0) == 0)
      model = extension.substr(4);
    else if (extension.rfind("FWVER=", 0) == 0)
      software = extension.substr(6);
    else if (extension.rfind("PROTVER=", 0) == 0)
      protocol_ = std::atoi(extension.c_str() + 8);
  }
  identified("u-blox", model, software, now);
}

void Setup::input(const uint8_t *data, size_t size, double now) {
  if (!started_)
    return;
  for (size_t i = 0; i < size; ++i) {
    uint8_t c = data[i];
    // text lines: NMEA like "$..." and Unicore logs "#..."
    if (c == '$' || (c == '#' && line_.empty())) {
      line_.assign(1, static_cast<char>(c));
    } else if (!line_.empty()) {
      if (c == '\r' || c == '\n') {
        line(line_, now);
        line_.clear();
      } else if (c < 0x20 || c > 0x7e || line_.size() >= kMaxLine) {
        line_.clear();
      } else {
        line_ += static_cast<char>(c);
      }
    }
    // binary UBX frames
    if (frame_.empty()) {
      if (c == 0xB5)
        frame_.push_back(c);
      continue;
    }
    frame_.push_back(c);
    if (frame_.size() == 2 && c != 0x62)
      frame_.assign(c == 0xB5, c); // the byte may start the real frame
    else if (frame_.size() == 6 &&
             static_cast<size_t>(frame_[4] | frame_[5] << 8) > kMaxPayload)
      frame_.clear();
    else if (frame_.size() >= 8)
      ubx(now);
  }
}

void Setup::poll(double now) {
  if (!started_ || info_.setup == ReceiverInfo::Setup::Ready || now < deadline_)
    return;
  switch (info_.setup) {
  case ReceiverInfo::Setup::Detecting:
    if (attempts_ >= kAttempts && probe_ == Probe::Unicore) {
      probe_ = Probe::Ublox;
      attempts_ = 0;
    } else if (attempts_ >= kAttempts && probe_ == Probe::Ublox) {
      probe_ = Probe::Quectel;
      attempts_ = 0;
    } else if (attempts_ >= kAttempts) {
      later(ReceiverInfo::Setup::Unknown,
            "receiver type not recognised, not configured", now);
      return;
    }
    probe(now);
    break;
  case ReceiverInfo::Setup::Unknown:
  case ReceiverInfo::Setup::Retrying:
    detect(now);
    break;
  case ReceiverInfo::Setup::Configuring:
    // a rebooting module need not answer, and must not be rebooted twice
    if (dialect_ == Dialect::Quectel && commands_.front() == "PAIR023")
      next(now);
    else if (attempts_ < kAttempts)
      command(now);
    else
      later(ReceiverInfo::Setup::Retrying, "no answer to: " + commands_.front(),
            now);
    break;
  default:
    break;
  }
}

std::optional<double> Setup::nextDeadline() const {
  if (!started_ || info_.setup == ReceiverInfo::Setup::Ready)
    return std::nullopt;
  return deadline_;
}

} // namespace receiver
