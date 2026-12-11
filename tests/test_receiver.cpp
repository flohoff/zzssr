/// Identification and configuration of the GNSS receiver.

#include "app/console.hpp"
#include "lib/engine.hpp"
#include "receiver/setup.hpp"
#include "receiver/ubx_monitor.hpp"

#include <catch2/catch_test_macros.hpp>

using receiver::Setup;
using zzssr::ReceiverInfo;
using zzssr::ReceiverSettings;
using State = ReceiverInfo::Setup;

namespace {

struct Quiet : zzssr::Logger {
  std::vector<std::string> lines;
  void log(zzssr::Severity, const char *, const std::string &text) override {
    lines.push_back(text);
  }
  bool has(const std::string &part) const {
    for (const auto &l : lines)
      if (l.find(part) != std::string::npos)
        return true;
    return false;
  }
};

struct Device {
  Quiet log;
  std::vector<std::string> sent;
  Setup setup;

  explicit Device(const ReceiverSettings &s = {})
      : setup(s, log, [this](const uint8_t *d, size_t n) {
          sent.emplace_back(reinterpret_cast<const char *>(d), n);
        }) {}
  void says(const std::string &text, double now) {
    setup.input(reinterpret_cast<const uint8_t *>(text.data()), text.size(),
                now);
  }
  State state() const { return setup.info().setup; }
};

const std::string kVersion =
    "#VERSIONA,96,GPS,FINE,2447,70677500,0,0,18,235;\"UM980\","
    "\"R4.10Build13504\",\"HRPT00-S10C-P\",\"0000\",\"ff27\","
    "\"2024/04/03\"*89930334\r\n";

std::string ok(const std::string &command) {
  return "$command," + command + ",response: OK*00\r\n";
}

/// A UBX frame with checksum.
std::string ubx(uint8_t cls, uint8_t id, const std::string &payload) {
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

std::string pad(std::string s, size_t size) {
  s.resize(size, '\0');
  return s;
}

ReceiverSettings full() {
  ReceiverSettings s;
  s.positionRate = 10;
  s.selectSystems = true;
  s.systems = {true, false, true, true, false};
  return s;
}

} // namespace

TEST_CASE("Unicore commands for the settings", "[receiver]") {
  CHECK(Setup::unicoreCommands({}).empty());
  CHECK(Setup::unicoreCommands(full()) ==
        std::vector<std::string>{"UNMASK GPS", "UNMASK GAL", "UNMASK BDS",
                                 "MASK GLO", "MASK QZSS", "GPGGA 0.1",
                                 "UNLOG GNGGA"});
  const std::pair<int, const char *> periods[] = {
      {1, "1"}, {2, "0.5"}, {5, "0.2"}, {10, "0.1"}, {20, "0.05"}};
  for (auto [rate, period] : periods) {
    ReceiverSettings s;
    s.positionRate = rate;
    CHECK(Setup::unicoreCommands(s).at(0) == std::string("GPGGA ") + period);
  }
  // nothing that would store settings or reset the receiver
  for (const auto &c : Setup::unicoreCommands(full()))
    for (const char *forbidden : {"SAVECONFIG", "FRESET", "RESET"})
      CHECK(c.find(forbidden) == std::string::npos);
}

TEST_CASE("impossible settings are refused", "[receiver]") {
  ReceiverSettings s;
  s.positionRate = 3;
  CHECK_THROWS(Device(s));
  s = {};
  s.selectSystems = true;
  s.systems = {false, false, false, false, false};
  CHECK_THROWS(Device(s));
}

TEST_CASE("a Unicore receiver is detected and configured", "[receiver]") {
  Device d(full());
  CHECK(d.state() == State::Idle);
  CHECK_FALSE(d.setup.nextDeadline());
  d.setup.restart(10);
  CHECK(d.sent == std::vector<std::string>{"VERSIONA\r\n"});
  CHECK(d.state() == State::Detecting);
  CHECK(*d.setup.nextDeadline() == 11);
  // other traffic, and the answer in pieces
  d.says("$GNGGA,1*00\r\n$command,VERSIONA,response: OK*45\r\n", 10.1);
  d.says(kVersion.substr(0, 40), 10.2);
  d.says(kVersion.substr(40), 10.3);
  CHECK(d.setup.info().vendor == "Unicore");
  CHECK(d.setup.info().model == "UM980");
  CHECK(d.setup.info().firmware == "R4.10Build13504 (2024/04/03)");
  CHECK(d.log.has("detected Unicore UM980, firmware R4.10Build13504"));
  CHECK(d.state() == State::Configuring);
  double now = 10.3;
  for (const std::string &command : Setup::unicoreCommands(full())) {
    REQUIRE(d.sent.back() == command + "\r\n");
    d.says(ok("something else"), now); // not the awaited answer
    CHECK(d.sent.back() == command + "\r\n");
    d.says(ok(command), now += 0.1);
  }
  CHECK(d.state() == State::Ready);
  CHECK(d.setup.info().failedCommands == 0);
  CHECK_FALSE(d.setup.nextDeadline());
  size_t count = d.sent.size();
  d.setup.poll(1000);
  CHECK(d.sent.size() == count);
  // after a reconnect everything is sent again
  d.setup.restart(2000);
  CHECK(d.sent.back() == "VERSIONA\r\n");
  CHECK(d.setup.info().model.empty());
  d.says(kVersion, 2000.1);
  CHECK(d.sent.back() == "UNMASK GPS\r\n");
}

TEST_CASE("rejected and unanswered commands", "[receiver]") {
  ReceiverSettings s;
  s.positionRate = 20;
  Device d(s);
  d.setup.restart(0);
  d.says(kVersion, 0);
  d.says("$command,GPGGA 0.05,response: PARSING FAILED FIELD OUT OF RANGE*5E"
         "\r\n",
         0.1);
  CHECK(d.setup.info().failedCommands == 1);
  CHECK(d.log.has("rejected: GPGGA 0.05"));
  d.says(ok("UNLOG GNGGA"), 0.2);
  CHECK(d.state() == State::Ready);
  CHECK(d.setup.info().failedCommands == 1);
}

TEST_CASE("an unanswered command repeats the whole setup", "[receiver]") {
  ReceiverSettings s;
  s.positionRate = 10;
  Device d(s);
  d.setup.restart(0);
  d.says(kVersion, 0);
  double now = 0;
  for (int i = 0; i < Setup::kAttempts; ++i)
    d.setup.poll(now += Setup::kTimeout);
  CHECK(d.state() == State::Retrying);
  CHECK(d.log.has("no answer to: GPGGA 0.1"));
  int attempts = 0;
  for (const auto &c : d.sent)
    attempts += c == "GPGGA 0.1\r\n";
  CHECK(attempts == Setup::kAttempts);
  d.setup.poll(now + Setup::kRetry - 0.1);
  CHECK(d.state() == State::Retrying);
  d.setup.poll(now += Setup::kRetry);
  CHECK(d.sent.back() == "VERSIONA\r\n");
  // the booted receiver answers
  d.says(kVersion, now);
  d.says(ok("GPGGA 0.1"), now);
  d.says(ok("UNLOG GNGGA"), now);
  CHECK(d.state() == State::Ready);
}

TEST_CASE("without settings the receiver is only identified", "[receiver]") {
  Device d;
  d.setup.restart(0);
  d.says(kVersion, 0.1);
  CHECK(d.state() == State::Ready);
  CHECK(d.sent.size() == 1);
}

TEST_CASE("a u-blox receiver is identified", "[receiver]") {
  Device d(full());
  d.setup.restart(0);
  double now = 0;
  for (int i = 0; i < Setup::kAttempts; ++i)
    d.setup.poll(now += 1);
  CHECK(d.sent.back().substr(0, 4) == std::string("\xB5\x62\x0A\x04", 4));
  std::string payload = pad("EXT CORE 1.00", 30) + pad("00190000", 10) +
                        pad("FWVER=HPG 2.00", 30) + pad("MOD=ZED-X20P", 30);
  std::string damaged = ubx(0x0A, 0x04, payload);
  damaged.back() ^= 1;
  d.says(damaged, now);
  d.says(ubx(0x01, 0x07, std::string(92, '\1')), now); // another message
  CHECK(d.state() == State::Detecting);
  d.says("noise\xB5" + ubx(0x0A, 0x04, payload), now);
  CHECK(d.state() == State::Ready);
  CHECK(d.setup.info().vendor == "u-blox");
  CHECK(d.setup.info().model == "ZED-X20P");
  CHECK(d.setup.info().firmware == "HPG 2.00");
  CHECK(d.log.has("not supported yet"));
}

namespace {

/// A ZED-X20P that has answered the poll.
void ublox(Device &d, double &now) {
  d.setup.restart(now);
  for (int i = 0; i < Setup::kAttempts; ++i)
    d.setup.poll(now += 1);
  d.says(ubx(0x0A, 0x04,
             pad("EXT HPG 2.12", 30) + pad("000B0000", 10) +
                 pad("FWVER=HPG 2.12", 30) + pad("PROTVER=50.12", 30) +
                 pad("MOD=ZED-X20P", 30)),
         now);
}

} // namespace

TEST_CASE("u-blox settings are one volatile VALSET", "[receiver]") {
  // version 0, RAM layer; GPS, GLO, GAL, BDS, QZSS on/off; 100 ms
  std::string payload("\0\1\0\0", 4);
  const std::pair<uint32_t, int> systems[] = {{0x1031001f, 1},
                                              {0x10310025, 0},
                                              {0x10310021, 1},
                                              {0x10310022, 1},
                                              {0x10310024, 0}};
  for (auto [key, on] : systems) {
    for (int i = 0; i < 4; ++i)
      payload += static_cast<char>(key >> 8 * i);
    payload += static_cast<char>(on);
  }
  payload += std::string("\x01\x00\x21\x30\x64\x00", 6);
  payload += std::string("\x06\x00\x93\x10\x01", 5);
  CHECK(Setup::ubloxValset(full()) == ubx(0x06, 0x8A, payload));
  ReceiverSettings rate;
  rate.positionRate = 1;
  CHECK(Setup::ubloxValset(rate) ==
        ubx(0x06, 0x8A,
            std::string("\0\1\0\0", 4) +
                std::string("\x01\x00\x21\x30\xE8\x03", 6) +
                std::string("\x06\x00\x93\x10\x01", 5)));
}

TEST_CASE("a u-blox receiver is configured", "[receiver]") {
  Device d(full());
  double now = 0;
  ublox(d, now);
  CHECK(d.setup.info().model == "ZED-X20P");
  CHECK(d.state() == State::Configuring);
  CHECK(d.sent.back() == Setup::ubloxValset(full()));
  // acknowledgement of something else, damaged, then the right one
  d.says(ubx(0x05, 0x01, std::string("\x06\x8B", 2)), now);
  std::string damaged = ubx(0x05, 0x01, std::string("\x06\x8A", 2));
  damaged.back() ^= 1;
  d.says(damaged, now);
  CHECK(d.state() == State::Configuring);
  d.says(ubx(0x05, 0x01, std::string("\x06\x8A", 2)), now);
  CHECK(d.state() == State::Ready);
  CHECK(d.setup.info().failedCommands == 0);
  CHECK(d.log.has("configured"));
}

TEST_CASE("a u-blox receiver is always set to high precision", "[receiver]") {
  Device d;
  double now = 0;
  ublox(d, now);
  CHECK(d.state() == State::Configuring);
  CHECK(d.sent.back() == Setup::ubloxValset({}));
  CHECK(d.sent.back().find(std::string("\x06\x00\x93\x10\x01", 5)) !=
        std::string::npos);
}

TEST_CASE("a refused or unanswered u-blox setting", "[receiver]") {
  Device d(full());
  double now = 0;
  ublox(d, now);
  d.says(ubx(0x05, 0x00, std::string("\x06\x8A", 2)), now);
  CHECK(d.state() == State::Ready);
  CHECK(d.setup.info().failedCommands == 1);
  CHECK(d.log.has("rejected: UBX-CFG-VALSET"));
  Device e(full());
  now = 0;
  ublox(e, now);
  size_t before = e.sent.size();
  for (int i = 0; i < Setup::kAttempts; ++i)
    e.setup.poll(now += Setup::kTimeout);
  CHECK(e.sent.size() == before + Setup::kAttempts - 1);
  CHECK(e.state() == State::Retrying);
}

namespace {

std::string nmea(const std::string &body) {
  return Setup::sentence(body) + "\r\n";
}

/// Bring a setup to the point where the module has identified itself and, for
/// an RTK variant, reported the receiver mode (empty: leave that unanswered).
void quectel(Device &d, double &now, const std::string &version,
             const std::string &mode = "1") {
  d.setup.restart(now);
  for (int i = 0; i < 2 * Setup::kAttempts; ++i)
    d.setup.poll(now += 1);
  REQUIRE(d.sent.back() == "$PQTMVERNO*58\r\n");
  d.says(nmea("PQTMVERNO," + version + ",2024/01/02,10:00:00"), now);
  if (!mode.empty() && d.sent.back() == nmea("PQTMCFGRCVRMODE,R"))
    d.says(nmea("PQTMCFGRCVRMODE,OK," + mode), now);
}

/// Answer the command in flight, which must be `command`.
void reply(Device &d, double now, const std::string &command,
           const std::string &answer) {
  REQUIRE(d.sent.back() == nmea(command));
  d.says(nmea(answer), now);
}

ReceiverSettings quectelSettings() {
  ReceiverSettings s;
  s.positionRate = 10;
  s.selectSystems = true;
  s.systems = {true, false, true, true, true};
  return s;
}

} // namespace

TEST_CASE("sentences carry their checksum", "[receiver]") {
  // examples of the protocol specification
  CHECK(Setup::sentence("PQTMVERNO") == "$PQTMVERNO*58");
  CHECK(Setup::sentence("PQTMSAVEPAR") == "$PQTMSAVEPAR*5A");
  CHECK(Setup::sentence("PQTMCFGCNST,R") == "$PQTMCFGCNST,R*2E");
  CHECK(Setup::sentence("PQTMCFGFIXRATE,W,1000") ==
        "$PQTMCFGFIXRATE,W,1000*59");
}

TEST_CASE("a Quectel receiver is identified", "[receiver]") {
  Device d;
  double now = 0;
  d.setup.restart(0);
  for (int i = 0; i < 2 * Setup::kAttempts; ++i)
    d.setup.poll(now += 1);
  d.says("$PQTMVERNO,LC29HEANR11A03S,2022/11/04,16:39:48*00\r\n", now);
  d.says(nmea("PQTMVERNO,ERROR,1"), now);
  CHECK(d.state() == State::Detecting); // wrong checksum and error reply
  d.says(nmea("PQTMVERNO,LC29HEANR11A03S,2022/11/04,16:39:48"), now);
  // without requested settings only the rover mode is looked at
  reply(d, now, "PQTMCFGRCVRMODE,R", "PQTMCFGRCVRMODE,OK,1");
  CHECK(d.state() == State::Ready);
  CHECK(d.setup.info().vendor == "Quectel");
  CHECK(d.setup.info().model == "LC29H(EA)");
  CHECK(d.setup.info().firmware == "LC29HEANR11A03S (2022/11/04)");
  CHECK(d.log.has("detected Quectel LC29H(EA)"));
  CHECK(d.sent.size() == 2 * Setup::kAttempts + 2);
}

TEST_CASE("an LC29H(AA) is not configured", "[receiver]") {
  Device d(quectelSettings());
  double now = 0;
  quectel(d, now, "LC29HAANR01A04S");
  CHECK(d.state() == State::Ready);
  CHECK(d.log.has("not supported yet"));
  CHECK(d.sent.size() == 2 * Setup::kAttempts + 1);
}

TEST_CASE("a module in base station mode is made a rover", "[receiver]") {
  Device d;
  double now = 0;
  quectel(d, now, "LC29HEANR11A03S", "2");
  reply(d, now, "PQTMCFGRCVRMODE,W,1", "PQTMCFGRCVRMODE,OK");
  reply(d, now, "PQTMSAVEPAR", "PQTMSAVEPAR,OK");
  reply(d, now, "PAIR023", "PAIR001,023,0");
  CHECK(d.state() == State::Ready);
  CHECK(d.log.has("not in rover mode"));
  CHECK(d.setup.info().failedCommands == 0);
}

TEST_CASE("Quectel settings are saved only if they differ", "[receiver]") {
  Device d(quectelSettings());
  double now = 0;
  quectel(d, now, "LC29HEANR11A03S");
  CHECK(d.state() == State::Configuring);
  reply(d, now, "PQTMCFGCNST,R", "PQTMCFGCNST,OK,1,0,1,1,1,0");
  reply(d, now, "PQTMCFGFIXRATE,R", "PQTMCFGFIXRATE,OK,100");
  CHECK(d.state() == State::Ready);
  CHECK(d.log.has("already as requested"));
  for (const auto &c : d.sent) {
    CHECK(c.find("SAVE") == std::string::npos);
    CHECK(c.find(",W,") == std::string::npos);
  }
}

TEST_CASE("Quectel settings are written, saved and applied", "[receiver]") {
  Device d(quectelSettings());
  double now = 0;
  quectel(d, now, "LC29HEANR11A03S");
  reply(d, now, "PQTMCFGCNST,R", "PQTMCFGCNST,OK,1,1,1,1,1,0");
  reply(d, now, "PQTMCFGFIXRATE,R", "PQTMCFGFIXRATE,OK,1000");
  reply(d, now, "PQTMCFGCNST,W,1,0,1,1,1,0", "PQTMCFGCNST,OK");
  reply(d, now, "PQTMCFGFIXRATE,W,100", "PQTMCFGFIXRATE,OK");
  reply(d, now, "PAIR382,1", "PAIR001,382,0");
  reply(d, now, "PAIR003", "PAIR001,003,0");
  reply(d, now, "PQTMSAVEPAR", "PQTMSAVEPAR,OK");
  reply(d, now, "PAIR002", "PAIR001,002,1"); // working on it
  CHECK(d.sent.back() == nmea("PAIR002"));
  d.says(nmea("PAIR001,002,0"), now);
  REQUIRE(d.sent.back() == nmea("PAIR023"));
  size_t sent = d.sent.size();
  d.setup.poll(now += Setup::kTimeout); // it reboots without answering
  CHECK(d.state() == State::Ready);
  CHECK(d.sent.size() == sent);
  CHECK(d.setup.info().failedCommands == 0);
  CHECK(d.log.has("saving the settings in the module"));

  // after the reboot the module has the values: nothing is written
  d.sent.clear();
  quectel(d, now, "LC29HEANR11A03S");
  reply(d, now, "PQTMCFGCNST,R", "PQTMCFGCNST,OK,1,0,1,1,1,0");
  reply(d, now, "PQTMCFGFIXRATE,R", "PQTMCFGFIXRATE,OK,100");
  CHECK(d.state() == State::Ready);

  // a module that lost them is not written a second time
  d.sent.clear();
  quectel(d, now, "LC29HEANR11A03S");
  reply(d, now, "PQTMCFGCNST,R", "PQTMCFGCNST,OK,1,1,1,1,1,0");
  reply(d, now, "PQTMCFGFIXRATE,R", "PQTMCFGFIXRATE,OK,100");
  CHECK(d.state() == State::Ready);
  CHECK(d.setup.info().failedCommands == 1);
  CHECK(d.log.has("not saving again"));
  for (const auto &c : d.sent)
    CHECK(c.find("SAVE") == std::string::npos);
}

TEST_CASE("slow Quectel settings leave the engine running", "[receiver]") {
  ReceiverSettings s;
  s.positionRate = 1;
  Device d(s);
  double now = 0;
  quectel(d, now, "LC29HEANR11A03S");
  reply(d, now, "PQTMCFGFIXRATE,R", "PQTMCFGFIXRATE,OK,2000");
  reply(d, now, "PQTMCFGFIXRATE,W,1000", "PQTMCFGFIXRATE,OK");
  reply(d, now, "PQTMSAVEPAR", "PQTMSAVEPAR,OK");
  reply(d, now, "PAIR023", "PAIR001,023,3"); // not supported
  CHECK(d.state() == State::Ready);
  CHECK(d.log.has("power cycle the module"));
}

TEST_CASE("a failing Quectel setup switches the engine on again",
          "[receiver]") {
  Device d(quectelSettings());
  double now = 0;
  quectel(d, now, "LC29HEANR11A03S");
  reply(d, now, "PQTMCFGCNST,R", "PQTMCFGCNST,ERROR,1");
  reply(d, now, "PQTMCFGFIXRATE,R", "PQTMCFGFIXRATE,OK,1000");
  reply(d, now, "PQTMCFGFIXRATE,W,100", "PQTMCFGFIXRATE,OK");
  reply(d, now, "PAIR382,1", "PAIR001,382,0");
  reply(d, now, "PAIR003", "PAIR001,003,0");
  for (int i = 0; i < Setup::kAttempts; ++i) // saving stays unanswered
    d.setup.poll(now += Setup::kTimeout);
  CHECK(d.state() == State::Retrying);
  CHECK(d.sent.back() == nmea("PAIR002"));
}

TEST_CASE("nothing is saved if the module refuses every change", "[receiver]") {
  ReceiverSettings s;
  s.selectSystems = true;
  s.systems = {true, true, true, true, false};
  Device d(s);
  double now = 0;
  for (int connection = 0; connection < 2; ++connection) {
    d.sent.clear();
    quectel(d, now, "LC29HEANR11A03S_RSA");
    reply(d, now, "PQTMCFGCNST,R", "PQTMCFGCNST,OK,1,1,1,1,1,0");
    if (connection == 0) {
      reply(d, now, "PQTMCFGCNST,W,1,1,1,1,0,0", "PQTMCFGCNST,ERROR,1");
      CHECK(d.log.has("only certain combinations"));
    }
    CHECK(d.state() == State::Ready);
    CHECK(d.setup.info().failedCommands == 1);
    for (const auto &c : d.sent)
      for (const char *forbidden : {"SAVE", "PAIR003", "PAIR023"})
        CHECK(c.find(forbidden) == std::string::npos);
  }
  CHECK(d.log.has("refused before, not sent again"));
}

TEST_CASE("Quectel modules stop at 10 Hz", "[receiver]") {
  ReceiverSettings s;
  s.positionRate = 20;
  Device d(s);
  double now = 0;
  quectel(d, now, "LC29HEANR11A03S");
  CHECK(d.state() == State::Ready);
  CHECK(d.setup.info().failedCommands == 1);
  CHECK(d.log.has("at most 10 Hz"));
}

TEST_CASE("an unknown receiver is asked again, less and less often",
          "[receiver]") {
  Device d;
  d.setup.restart(0);
  double now = 0;
  auto fail = [&] {
    for (int i = 0; i < 3 * Setup::kAttempts; ++i)
      d.setup.poll(now += Setup::kTimeout);
    REQUIRE(d.state() == State::Unknown);
  };
  for (double pause : {5.0, 10.0, 20.0, 30.0, 30.0}) {
    fail();
    CHECK(*d.setup.nextDeadline() == now + pause);
    size_t sent = d.sent.size();
    d.setup.poll(now + pause - 0.1);
    CHECK(d.sent.size() == sent);
    d.setup.poll(now += pause);
    CHECK(d.sent.back() == "VERSIONA\r\n");
  }
  int warnings = 0;
  for (const auto &line : d.log.lines)
    warnings += line.find("not recognised") != std::string::npos;
  CHECK(warnings == 5); // the logger sees all, only the first as a warning
  // a new connection starts quickly again
  d.setup.restart(now);
  fail();
  CHECK(*d.setup.nextDeadline() == now + Setup::kRetry);
  // a late answer counts too
  d.says(kVersion, now);
  CHECK(d.state() == State::Ready);
}

TEST_CASE("disabled setup sends nothing", "[receiver]") {
  ReceiverSettings s = full();
  s.enabled = false;
  Device d(s);
  d.setup.restart(0);
  d.says(kVersion, 0);
  d.setup.poll(100);
  CHECK(d.sent.empty());
  CHECK(d.state() == State::Idle);
}

TEST_CASE("the engine repeats the setup", "[receiver][engine]") {
  Quiet log;
  std::vector<std::string> sent;
  zzssr::Config c;
  c.refDatum = c.ssrDatum;
  zzssr::Engine engine(c, log, [&](const uint8_t *d, size_t n) {
    sent.emplace_back(reinterpret_cast<const char *>(d), n);
  });
  auto says = [&](const std::string &text, double now) {
    engine.receiverInput(reinterpret_cast<const uint8_t *>(text.data()),
                         text.size(), now);
  };
  engine.receiverConnected(0);
  CHECK(sent.size() == 1);
  REQUIRE(engine.nextDeadline());
  says(kVersion, 0.2); // first data does not start over
  CHECK(sent.size() == 1);
  CHECK(engine.state(0.2).device.model == "UM980");
  says("$GNGGA\r\n", 1);
  says("$GNGGA\r\n", 4);
  CHECK(sent.size() == 1);
  says("$GNGGA\r\n", 20); // back after a silence
  CHECK(sent.size() == 2);
  CHECK(engine.state(20).device.setup == State::Detecting);
  engine.receiverConnected(30);
  CHECK(sent.size() == 3);

  std::string status;
  says(kVersion, 30.1);
  for (const auto &line : app::describe(engine.state(30.1)))
    status += line + "\n";
  CHECK(status.find("device    ready: Unicore UM980") != std::string::npos);
}

TEST_CASE("without a connect call setup starts with the first data",
          "[receiver][engine]") {
  Quiet log;
  int sent = 0;
  zzssr::Config c;
  c.refDatum = c.ssrDatum;
  zzssr::Engine engine(c, log, [&](const uint8_t *, size_t) { ++sent; });
  engine.poll(0);
  CHECK(sent == 0);
  uint8_t byte = 'x';
  engine.receiverInput(&byte, 1, 1);
  CHECK(sent == 1);
}

TEST_CASE("system lists", "[receiver][app]") {
  auto g = app::parseSystems("gps,gal,beidou");
  REQUIRE(g);
  CHECK(g->gps);
  CHECK(g->galileo);
  CHECK(g->beidou);
  CHECK_FALSE(g->glonass);
  CHECK_FALSE(g->qzss);
  CHECK(app::parseSystems("glonass,qzss")->glonass);
  for (const char *bad : {"", "gps,", "gps,mars", "GPS"})
    CHECK_FALSE(app::parseSystems(bad));
}

TEST_CASE("a SPARTN receiver is reset once before it is configured",
          "[receiver]") {
  ReceiverSettings s;
  s.spartnReset = true;
  Device d(s);
  double now = 0;
  ublox(d, now);
  // the reset, nothing configured yet, and the receiver is not known to be
  // ready
  CHECK(d.sent.back() == Setup::ubloxReset());
  CHECK(d.setup.info().setup == ReceiverInfo::Setup::Detecting);
  CHECK(d.log.has("resetting the receiver"));
  // it is asked again only after its pause
  size_t sent = d.sent.size();
  d.setup.poll(now + Setup::kResetPause - 1);
  CHECK(d.sent.size() == sent);
  d.setup.poll(now += Setup::kResetPause);
  CHECK(d.sent.back().substr(0, 4) == std::string("\xB5\x62\x0A\x04", 4));
  // back again: now it is configured, without a second reset
  d.says(ubx(0x0A, 0x04,
             pad("EXT HPG 2.12", 30) + pad("000B0000", 10) +
                 pad("FWVER=HPG 2.12", 30) + pad("PROTVER=50.12", 30) +
                 pad("MOD=ZED-X20P", 30)),
         now);
  CHECK(d.sent.back() == Setup::ubloxValset(s));
  d.says(ubx(0x05, 0x01, std::string("\x06\x8A", 2)), now);
  CHECK(d.state() == State::Ready);
  // a reconnection does not reset it again
  d.setup.restart(now);
  d.says(ubx(0x0A, 0x04,
             pad("EXT HPG 2.12", 30) + pad("000B0000", 10) +
                 pad("FWVER=HPG 2.12", 30) + pad("PROTVER=50.12", 30) +
                 pad("MOD=ZED-X20P", 30)),
         now);
  CHECK(d.sent.back() == Setup::ubloxValset(s));
}

TEST_CASE("the reset frame is a hot start", "[receiver]") {
  CHECK(Setup::ubloxReset() == ubx(0x06, 0x04, std::string("\0\0\1\0", 4)));
}

TEST_CASE("other receivers are not reset", "[receiver]") {
  ReceiverSettings s;
  s.spartnReset = true;
  Device d(s);
  d.setup.restart(0);
  d.says(kVersion, 0);
  for (const auto &c : d.sent)
    CHECK(c != Setup::ubloxReset());
}

namespace {

/// UBX-RXM-COR: protocol, error status (1 = free), used (2 = used), message.
std::string cor(unsigned protocol, unsigned error, unsigned used, int type,
                int subtype) {
  uint32_t status = protocol | error << 5 | used << 7;
  std::string p(12, '\0');
  for (int i = 0; i < 4; ++i)
    p[4 + i] = static_cast<char>(status >> 8 * i);
  p[8] = static_cast<char>(type & 0xFF);
  p[9] = static_cast<char>(type >> 8);
  p[10] = static_cast<char>(subtype & 0xFF);
  p[11] = static_cast<char>(subtype >> 8);
  return ubx(0x02, 0x34, p);
}

/// One UBX-NAV-SIG block: system, satellite, source, flags and the
/// pseudorange residual in tenths of a metre.
std::string sig(int gnss, int source, unsigned flags, int sv = 0,
                int residual = 0) {
  std::string b(16, '\0');
  b[0] = static_cast<char>(gnss);
  b[1] = static_cast<char>(sv);
  b[4] = static_cast<char>(residual & 0xFF);
  b[5] = static_cast<char>(residual >> 8 & 0xFF);
  b[8] = static_cast<char>(source);
  b[10] = static_cast<char>(flags & 0xFF);
  b[11] = static_cast<char>(flags >> 8);
  return b;
}

bool has(const std::vector<std::string> &lines, const std::string &text) {
  for (const std::string &l : lines)
    if (l.find(text) != std::string::npos)
      return true;
  return false;
}

} // namespace

TEST_CASE("the receiver's view of the corrections is logged", "[receiver]") {
  receiver::UbxMonitor m;
  std::string frame = cor(2, 1, 2, 0, 0);
  // half a frame says nothing yet
  auto lines = m.input(reinterpret_cast<const uint8_t *>(frame.data()), 10, 0);
  CHECK(lines.empty());
  lines = m.input(reinterpret_cast<const uint8_t *>(frame.data()) + 10,
                  frame.size() - 10, 0);
  CHECK(has(lines, "SPARTN OCB GPS: error free, used"));
  // the same status again is not worth a line
  lines =
      m.input(reinterpret_cast<const uint8_t *>(frame.data()), frame.size(), 1);
  CHECK(lines.empty());
  // a change is
  std::string notUsed = cor(2, 1, 1, 0, 0);
  lines = m.input(reinterpret_cast<const uint8_t *>(notUsed.data()),
                  notUsed.size(), 2);
  CHECK(has(lines, "NOT used, was error free, used"));
  // other protocols and message kinds
  std::string rtcm = cor(1, 1, 2, 1004, 0), gad = cor(2, 1, 2, 2, 0),
              hpac = cor(2, 2, 1, 1, 2);
  lines =
      m.input(reinterpret_cast<const uint8_t *>(rtcm.data()), rtcm.size(), 3);
  CHECK(has(lines, "RTCM3 message 1004-0"));
  lines = m.input(reinterpret_cast<const uint8_t *>(gad.data()), gad.size(), 3);
  CHECK(has(lines, "SPARTN GAD"));
  lines =
      m.input(reinterpret_cast<const uint8_t *>(hpac.data()), hpac.size(), 3);
  CHECK(has(lines, "SPARTN HPAC Galileo: ERRONEOUS, NOT used"));
}

TEST_CASE("a summary of messages and signals follows now and then",
          "[receiver]") {
  receiver::UbxMonitor m;
  std::string payload(8, '\0');
  payload[5] = 3; // three signals
  payload +=
      sig(0, 1, 0x40, 5, 13) + sig(0, 0, 0, 7, -25) + sig(2, 7, 0xC0, 11, 0);
  std::string navSig = ubx(0x01, 0x43, payload);
  std::string used = cor(2, 1, 2, 0, 0), notUsed = cor(2, 1, 1, 0, 2);
  std::string all = navSig + used + used + notUsed;
  m.input(reinterpret_cast<const uint8_t *>(all.data()), all.size(), 0);
  auto lines = m.input(nullptr, 0, receiver::UbxMonitor::kInterval);
  REQUIRE(lines.size() == 4);
  CHECK(lines[0].find("SPARTN OCB GPS: 2 used") != std::string::npos);
  CHECK(lines[0].find("SPARTN OCB Galileo: 0 used, 1 NOT used") !=
        std::string::npos);
  CHECK(lines[1].find("GPS 2 signals (none 1, SBAS 1; code corrected 1, "
                      "carrier corrected 0)") != std::string::npos);
  CHECK(lines[1].find("Galileo 1 signals (SPARTN 1; code corrected 1, "
                      "carrier corrected 1)") != std::string::npos);
  // the residuals of all satellites
  CHECK(lines[2] == "receiver pseudorange residuals GPS (satellite/signal "
                    "metres): 5/0 +1.3, 7/0 -2.5");
  CHECK(lines[3] == "receiver pseudorange residuals Galileo "
                    "(satellite/signal metres): 11/0 +0.0");
  // nothing in between, and silence is reported as such
  CHECK(m.input(nullptr, 0, receiver::UbxMonitor::kInterval + 1).empty());
  lines = m.input(nullptr, 0, 2 * receiver::UbxMonitor::kInterval);
  CHECK(has(lines, "no correction messages"));
}

TEST_CASE("the debug settings enable the receiver's status messages",
          "[receiver]") {
  ReceiverSettings plain, debug;
  debug.spartnDebug = true;
  std::string withDebug = Setup::ubloxValset(debug);
  CHECK(withDebug.size() > Setup::ubloxValset(plain).size());
  // keys 0x209106b9 and 0x20910348, little endian, each with the value 1
  CHECK(withDebug.find(std::string("\xB9\x06\x91\x20\x01", 5)) !=
        std::string::npos);
  CHECK(withDebug.find(std::string("\x48\x03\x91\x20\x01", 5)) !=
        std::string::npos);
  CHECK(Setup::ubloxValset(plain).find(std::string("\xB9\x06\x91\x20", 4)) ==
        std::string::npos);
}

TEST_CASE("information messages of the receiver are passed on", "[receiver]") {
  receiver::UbxMonitor m;
  // UBX-INF-WARNING with a text and a control character
  std::string text = "SPARTN: key missing\n";
  std::string frame = ubx(0x04, 0x01, text);
  auto lines =
      m.input(reinterpret_cast<const uint8_t *>(frame.data()), frame.size(), 0);
  REQUIRE(lines.size() == 1);
  CHECK(lines[0] == "receiver says (warning): SPARTN: key missing");
  // every kind of message is enabled
  ReceiverSettings debug;
  debug.spartnDebug = true;
  // key 0x20920004 with all five flags
  CHECK(Setup::ubloxValset(debug).find(
            std::string("\x04\x00\x92\x20\x1F", 5)) != std::string::npos);
}

TEST_CASE("the USB port counters are reported", "[receiver]") {
  // UBX-MON-COMMS: protocols UBX, NMEA, RTCM3, SPARTN; two ports
  auto le = [](std::string &s, size_t at, uint32_t v, size_t n) {
    for (size_t i = 0; i < n; ++i)
      s[at + i] = static_cast<char>(v >> 8 * i & 0xFF);
  };
  std::string p(8 + 2 * 40, '\0');
  p[1] = 2;
  p[4] = 0;
  p[5] = 1;
  p[6] = 5;
  p[7] = 6;
  // the first port is not USB and must be ignored
  le(p, 8, 0x0400, 2);
  le(p, 8 + 20 + 6, 999, 2);
  // the second one is, with 213 SPARTN messages, 66 skipped bytes
  le(p, 48, 0x0300, 2);
  le(p, 48 + 12, 16222, 4);
  le(p, 48 + 18, 3, 2);
  le(p, 48 + 20 + 6, 213, 2);
  le(p, 48 + 36, 66, 4);
  receiver::UbxMonitor m;
  std::string frame = ubx(0x0A, 0x36, p);
  m.input(reinterpret_cast<const uint8_t *>(frame.data()), frame.size(), 0);
  auto lines = m.input(nullptr, 0, receiver::UbxMonitor::kInterval);
  CHECK(has(lines, "receiver USB port: 213 SPARTN messages parsed (213 in the "
                   "last 10 s), 66 bytes skipped (66 more), 16222 bytes "
                   "received, 3 overruns"));
  // only what is new is reported the next time
  le(p, 48 + 20 + 6, 223, 2);
  frame = ubx(0x0A, 0x36, p);
  m.input(reinterpret_cast<const uint8_t *>(frame.data()), frame.size(),
          receiver::UbxMonitor::kInterval);
  lines = m.input(nullptr, 0, 2 * receiver::UbxMonitor::kInterval);
  CHECK(has(lines, "223 SPARTN messages parsed (10 in the last 10 s), 66 bytes "
                   "skipped (0 more)"));
  // the setting that makes the receiver send it
  ReceiverSettings debug;
  debug.spartnDebug = true;
  CHECK(Setup::ubloxValset(debug).find(
            std::string("\x52\x03\x91\x20\x05", 5)) != std::string::npos);
}
