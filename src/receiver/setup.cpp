#include "receiver/setup.hpp"

#include <algorithm>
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

/// A NUL padded string of a UBX payload.
std::string padded(const std::vector<uint8_t> &data, size_t from, size_t size) {
  std::string s;
  for (size_t i = from; i < from + size && i < data.size() && data[i]; ++i)
    if (data[i] >= 0x20 && data[i] < 0x7f)
      s += static_cast<char>(data[i]);
  return s;
}
} // namespace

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
  send(commands_.front());
}

void Setup::later(ReceiverInfo::Setup state, const std::string &why,
                  double now) {
  double pause =
      std::min(kRetry * (1 << std::min(failures_, 8)), kLongestRetry);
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
  if (wanted && vendor == "Unicore") {
    for (std::string &c : unicoreCommands(settings_))
      commands_.push_back(std::move(c));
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
  } else if (info_.setup == ReceiverInfo::Setup::Configuring) {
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
  bool version = frame_[2] == 0x0A && frame_[3] == 0x04 &&
                 a == frame_[6 + length] && b == frame_[7 + length];
  std::vector<uint8_t> payload(frame_.begin() + 6, frame_.begin() + 6 + length);
  frame_.clear();
  if (!version || length < 40 ||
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
    if (attempts_ < kAttempts)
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
