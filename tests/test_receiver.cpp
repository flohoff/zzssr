/// Identification and configuration of the GNSS receiver.

#include "app/console.hpp"
#include "lib/engine.hpp"
#include "receiver/setup.hpp"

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

TEST_CASE("an unknown receiver is asked again, less and less often",
          "[receiver]") {
  Device d;
  d.setup.restart(0);
  double now = 0;
  auto fail = [&] {
    for (int i = 0; i < 2 * Setup::kAttempts; ++i)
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
