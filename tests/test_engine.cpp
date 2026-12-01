/// The library interface with its logger and state, and the program's helpers.

#include "app/console.hpp"
#include "app/links.hpp"
#include "app/recorder.hpp"
#include "lib/engine.hpp"
#include "support_eph.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdlib>
#include <fstream>
#include <sstream>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

using namespace testing;
using zzssr::Severity;
using zzssr::Stage;

namespace {

struct Recorder : zzssr::Logger {
  struct Line {
    Severity severity;
    std::string source, text;
  };
  std::vector<Line> lines;
  Severity minimum = Severity::Debug;

  void log(Severity s, const char *source, const std::string &text) override {
    lines.push_back({s, source, text});
  }
  bool wants(Severity s) const override { return s >= minimum; }
  int count(const std::string &part) const {
    int n = 0;
    for (const Line &l : lines)
      n += l.text.find(part) != std::string::npos;
    return n;
  }
};

/// An engine without datum transformation and station offset.
struct Setup {
  Recorder log;
  std::vector<Bytes> sent;
  std::unique_ptr<zzssr::Engine> engine;

  explicit Setup(Severity minimum = Severity::Debug,
                 const zzssr::ReceiverSettings &receiver = {}) {
    log.minimum = minimum;
    zzssr::Config c;
    c.refDatum = c.ssrDatum;
    c.stationOffset = 0;
    c.receiver = receiver;
    c.receiver.enabled = false; // only corrections reach the output
    engine = std::make_unique<zzssr::Engine>(
        c, log,
        [this](const uint8_t *d, size_t n) { sent.emplace_back(d, d + n); });
  }
  void dab(const Bytes &payload, double now) {
    Bytes f = frame(payload);
    engine->correctionInput(f.data(), f.size(), now);
  }
  void receiver(const std::string &text, double now) {
    engine->receiverInput(reinterpret_cast<const uint8_t *>(text.data()),
                          text.size(), now);
  }
};

/// GGA at the equator for GPS second of day `second` (18 leap seconds).
std::string gga(int second, int quality = 1) {
  int utc = second - 18;
  char body[128];
  std::snprintf(body, sizeof body,
                "GNGGA,%02d%02d%02d.00,0000.0000,N,00000.0000,E,%d,17,0.6,"
                "0.000,M,0.000,M,%s,",
                utc / 3600, utc / 60 % 60, utc % 60, quality,
                quality > 1 ? "1.5" : "");
  unsigned sum = 0;
  for (const char *p = body; *p; ++p)
    sum ^= static_cast<unsigned char>(*p);
  char line[160];
  std::snprintf(line, sizeof line, "$%s*%02X\r\n", body, sum);
  return line;
}

/// Feed one complete interval: a GPS satellite straight above.
void corrections(Setup &s, double now) {
  Kepler k;
  k.omega0 = std::remainder(kEarthRate * 7200 / M_PI, 2.0);
  s.dab(rtcm1019(k), now);
  s.dab(zm011({{{ssrz::GPS, {5}}}}, {{{ssrz::GPS, {5}}}}), now);
  s.dab(zm012(0, {lowRateMeta({}), vtecMeta()}), now);
  BitWriter tag = message(9);
  tag.pc(6, 2, 1).u(2447, 12).u(7190, 20);
  s.dab(tag.bytes(), now);
  BitWriter low = message(2);
  low.u(0, 2).flag(false).u(0, 10).flag(true).flags({1});
  low.u(k.iod, 8).block({0}).block({0}).block({0}).block({0});
  low.block({0, 0});
  for (int i = 0; i < 3; ++i)
    low.flag(true).u(0, 16).pc(0, 1);
  s.dab(low.bytes(), now);
  BitWriter vtec = message(6);
  vtec.u(0, 10).flag(true).pc(0, 3, 1).rice(100000, 10, true);
  s.dab(vtec.bytes(), now);
}

} // namespace

TEST_CASE("a fresh engine has seen nothing", "[engine]") {
  Setup s;
  zzssr::State state = s.engine->state(100);
  CHECK(state.stage == Stage::NoCorrectionInput);
  CHECK_FALSE(state.dab.alive);
  CHECK(state.dab.age == -1);
  CHECK_FALSE(state.receiver.alive);
  CHECK_FALSE(state.ssr.complete);
  CHECK_FALSE(state.rover.known);
  CHECK_FALSE(state.output.active);
  CHECK_FALSE(s.engine->nextDeadline());
  s.engine->poll(100);
  CHECK(s.sent.empty());
  // missing antennas are worth a warning
  CHECK(s.log.count("antenna") == 1);
}

TEST_CASE("from the first data to an RTK fix", "[engine]") {
  Setup s;
  corrections(s, 10);
  s.engine->poll(10);
  zzssr::State state = s.engine->state(10);
  CHECK(state.stage == Stage::NoReceiver);
  CHECK(state.dab.alive);
  CHECK(state.dab.frames == 6);
  CHECK(state.ssr.timeKnown);
  CHECK(state.ssr.metadata);
  CHECK(state.ssr.satelliteGroups);
  CHECK(state.ssr.lowRate.expected);
  CHECK(state.ssr.lowRate.current);
  CHECK(state.ssr.globalIono.current);
  CHECK_FALSE(state.ssr.highRate.expected);
  CHECK(state.ssr.complete);
  CHECK(state.ssr.messages == 5);
  CHECK(state.gps.corrected == 1);
  CHECK(state.gps.withEphemeris == 1);
  CHECK(state.galileo.corrected == 0);
  CHECK(s.log.count("time received") == 1);
  CHECK(s.log.count("metadata received") == 1);
  CHECK(s.log.count("corrections complete") == 1);

  s.receiver(gga(7200, 0), 11);
  CHECK(s.engine->state(11).stage == Stage::NoPosition);
  CHECK_FALSE(s.engine->nextDeadline());

  s.receiver(gga(7201), 12);
  CHECK(s.engine->state(12).stage == Stage::Acquiring);
  REQUIRE(s.engine->nextDeadline());
  CHECK(*s.engine->nextDeadline() == Catch::Approx(12.8));
  s.receiver(gga(7201), 12.1); // repeated sentence
  s.engine->poll(12.5);
  CHECK(s.sent.empty()); // not yet due
  s.engine->poll(12.8);
  CHECK(s.sent.size() == 1);
  CHECK_FALSE(s.engine->nextDeadline());
  state = s.engine->state(12.9);
  CHECK(state.stage == Stage::Sending);
  CHECK(state.output.active);
  CHECK(state.output.epochs == 1);
  CHECK(state.output.satellites == 1);
  CHECK(state.output.timeOfWeek == Catch::Approx(7202));
  CHECK(state.output.stationSet);
  CHECK(state.gps.sent == 1);
  CHECK(state.receiver.frames == 3);
  CHECK(s.log.count("virtual reference station") == 1);

  s.receiver(gga(7202, 5), 13);
  s.engine->poll(13.8);
  CHECK(s.engine->state(13.8).stage == Stage::RtkFloat);
  s.receiver(gga(7203, 4), 14);
  s.engine->poll(14.8);
  state = s.engine->state(14.8);
  CHECK(state.stage == Stage::RtkFixed);
  CHECK(state.rover.quality == 4);
  CHECK(state.rover.satellites == 17);
  CHECK(state.rover.hdop == Catch::Approx(0.6));
  CHECK(state.rover.correctionAge == Catch::Approx(1.5));
  CHECK(s.log.count("position: RTK fixed") == 1);
  CHECK(s.sent.size() == 3);

  // everything goes silent
  s.engine->poll(40);
  state = s.engine->state(40);
  CHECK_FALSE(state.dab.alive);
  CHECK_FALSE(state.receiver.alive);
  CHECK_FALSE(state.rover.known);
  CHECK(state.rover.quality == 0);
  CHECK_FALSE(state.output.active);
  CHECK(state.stage == Stage::NoCorrectionInput);
  CHECK(s.log.count("no more data") == 2);
  CHECK(s.log.count("stopped sending") == 1);
  // and the corrections age
  state = s.engine->state(200);
  CHECK_FALSE(state.ssr.lowRate.current);
  CHECK_FALSE(state.ssr.complete);
}

TEST_CASE("only the selected systems are sent", "[engine]") {
  zzssr::ReceiverSettings r;
  r.selectSystems = true;
  r.systems = {false, false, true, false, false};
  Setup galileo(Severity::Debug, r);
  r.systems.gps = true;
  Setup both(Severity::Debug, r);
  for (Setup *s : {&galileo, &both}) {
    corrections(*s, 10); // a GPS satellite only
    s->receiver(gga(7201), 11);
    s->engine->poll(11.8);
  }
  CHECK(galileo.sent.empty());
  CHECK(both.sent.size() == 1);
}

TEST_CASE("only whole seconds produce epochs", "[engine]") {
  Setup s;
  std::string half = gga(7201);
  half.replace(half.find(".00,"), 3, ".50");
  // correct the checksum for the changed digit
  size_t star = half.find('*');
  unsigned sum = 0;
  for (size_t i = 1; i < star; ++i)
    sum ^= static_cast<unsigned char>(half[i]);
  char check[3];
  std::snprintf(check, sizeof check, "%02X", sum);
  half.replace(star + 1, 2, check);
  s.receiver(half, 1);
  CHECK(s.engine->state(1).receiver.frames == 1);
  CHECK_FALSE(s.engine->nextDeadline());
}

TEST_CASE("an epoch that is far too late is dropped", "[engine]") {
  Setup s;
  corrections(s, 10);
  s.receiver(gga(7201), 11);
  s.engine->poll(20);
  CHECK(s.sent.empty());
  CHECK_FALSE(s.engine->nextDeadline());
}

TEST_CASE("bad input is counted and logged", "[engine]") {
  Setup s;
  BitWriter broken = message(9); // a time tag that ends too early
  s.dab(broken.bytes(), 1);
  Bytes damaged = frame(message(9).bytes());
  damaged.back() ^= 1;
  s.engine->correctionInput(damaged.data(), damaged.size(), 2);
  zzssr::State state = s.engine->state(2);
  CHECK(state.ssr.errors == 1);
  CHECK(state.dab.errors >= 1);
  CHECK(s.log.count("not decoded") == 1);
  s.engine->correctionInput(nullptr, 0, 100);
  CHECK(s.engine->state(100).dab.age == Catch::Approx(98));
}

TEST_CASE("the logger chooses what it gets", "[engine]") {
  Setup s(Severity::Warning);
  corrections(s, 10);
  s.engine->poll(10);
  s.engine->poll(40);
  for (const auto &line : s.log.lines)
    CHECK(line.severity >= Severity::Warning);
  CHECK(s.log.count("no more data") == 1);
}

TEST_CASE("unusable configurations", "[engine]") {
  Recorder log;
  zzssr::Config c; // needs datum definitions
  auto make = [&] { zzssr::Engine e(c, log, [](const uint8_t *, size_t) {}); };
  CHECK_THROWS(make());
  std::istringstream none("# nothing\n");
  c.datums = &none;
  CHECK_THROWS(make());
  c.refDatum = c.ssrDatum;
  std::istringstream empty("");
  c.antennas = &empty;
  CHECK_THROWS(make());
}

TEST_CASE("severity names and state text", "[app]") {
  CHECK(app::parseSeverity("debug") == Severity::Debug);
  CHECK(app::parseSeverity("error") == Severity::Error);
  CHECK_FALSE(app::parseSeverity("loud"));

  Setup s;
  auto text = [&](double now) {
    std::string all;
    for (const auto &line : app::describe(s.engine->state(now)))
      all += line + "\n";
    return all;
  };
  CHECK(text(1).find("no data yet") != std::string::npos);
  CHECK(text(1).find("nothing sent") != std::string::npos);
  corrections(s, 10);
  s.receiver(gga(7201, 4), 11);
  s.engine->poll(11.8);
  std::string now = text(12);
  CHECK(now.find("== RTK fixed") == 0);
  CHECK(now.find("SSR       complete") != std::string::npos);
  CHECK(now.find("iono-global 2s") != std::string::npos);
  CHECK(now.find("GPS 1/1/1") != std::string::npos);
}

namespace {
std::string temporaryDirectory() {
  char name[] = "/tmp/zzssr-test-XXXXXX";
  REQUIRE(mkdtemp(name));
  return name;
}

int connectTo(const std::string &path) {
  sockaddr_un a{};
  a.sun_family = AF_UNIX;
  std::snprintf(a.sun_path, sizeof a.sun_path, "%s", path.c_str());
  int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  if (connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof a) != 0) {
    close(fd);
    return -1;
  }
  return fd;
}
} // namespace

TEST_CASE("unix listener", "[app]") {
  std::string dir = temporaryDirectory(), path = dir + "/dab";
  {
    app::UnixListener listener(path);
    CHECK_THROWS(app::UnixListener(path)); // in use
    // the probe of the refused listener is a connection too
    listener.accept();
    int sender = connectTo(path);
    REQUIRE(sender >= 0);
    REQUIRE(listener.accept());
    REQUIRE(write(sender, "abc", 3) == 3);
    uint8_t data[8];
    CHECK(listener.read(data, sizeof data) == 3);
    CHECK(listener.read(data, sizeof data) == 0); // nothing more
    CHECK(listener.clientFd() >= 0);
    close(sender);
    CHECK(listener.read(data, sizeof data) == 0);
    CHECK(listener.clientFd() == -1);
  }
  CHECK(access(path.c_str(), F_OK) != 0); // removed

  // a stale socket is replaced, another file is not
  sockaddr_un a{};
  a.sun_family = AF_UNIX;
  std::snprintf(a.sun_path, sizeof a.sun_path, "%s", path.c_str());
  int stale = socket(AF_UNIX, SOCK_STREAM, 0);
  REQUIRE(bind(stale, reinterpret_cast<sockaddr *>(&a), sizeof a) == 0);
  close(stale);
  {
    app::UnixListener replaced(path);
  }
  std::ofstream(path) << "data";
  CHECK_THROWS(app::UnixListener(path));
  std::string content;
  std::ifstream(path) >> content;
  CHECK(content == "data");
  unlink(path.c_str());
  rmdir(dir.c_str());
}

TEST_CASE("serving the receiver data over TCP", "[app]") {
  CHECK_THROWS(app::TcpServer(""));
  CHECK_THROWS(app::TcpServer("port"));
  CHECK_THROWS(app::TcpServer("70000"));
  CHECK_THROWS(app::TcpServer(":2000"));

  app::TcpServer server("0"); // any free port
  CHECK_THROWS(app::TcpServer(std::to_string(server.port())));
  auto serve = [&] {
    std::vector<pollfd> set;
    server.watch(set);
    poll(set.data(), set.size(), 100);
    return server.handle(set.data(), set.size());
  };
  app::ReceiverLink client("tcp:127.0.0.1:" + std::to_string(server.port()),
                           115200);
  REQUIRE(client.open().empty());
  CHECK(serve().size() == 1);
  REQUIRE(server.clients() == 1);

  const uint8_t data[] = {'$', 'G', 0, 0xD3};
  CHECK(server.send(data, 4).empty());
  pollfd readable{client.fd(), POLLIN, 0};
  REQUIRE(poll(&readable, 1, 1000) == 1);
  uint8_t got[8];
  REQUIRE(client.read(got, sizeof got) == 4);
  CHECK(std::equal(data, data + 4, got));

  // input is discarded, a closed connection noticed
  CHECK(client.send(data, 4));
  CHECK(serve().empty());
  client.close();
  CHECK(serve().size() == 1);
  CHECK(server.clients() == 0);

  // a consumer that does not read is dropped
  REQUIRE(client.open().empty());
  serve();
  std::vector<uint8_t> block(4096);
  for (int i = 0; i < 10000 && server.clients(); ++i)
    server.send(block.data(), block.size());
  CHECK(server.clients() == 0);
}

TEST_CASE("receiver link addresses and failures", "[app]") {
  CHECK_THROWS(app::ReceiverLink("/dev/null", 1234));
  CHECK_THROWS(app::ReceiverLink("tcp:host", 115200));
  app::ReceiverLink missing("/nonexistent/tty", 115200);
  CHECK_FALSE(missing.open().empty());
  uint8_t byte = 0;
  CHECK(missing.read(&byte, 1) == 0);
  CHECK_FALSE(missing.send(&byte, 1));
  app::ReceiverLink file("/dev/null", 115200);
  CHECK(file.open().find("not a serial") != std::string::npos);
}

TEST_CASE("recording the input streams", "[app]") {
  std::string dir = temporaryDirectory(), path = dir + "/run.rec";
  const uint8_t binary[] = {0xD3, 0x00, '\n', 0xFF};
  {
    app::Recorder none;
    CHECK_FALSE(none.active());
    CHECK(none.write("dab", 1, binary, 4)); // nothing to do, no failure

    app::Recorder r;
    r.open(path);
    CHECK(r.active());
    CHECK(r.write("dab", 1700000000.5, binary, 4));
    CHECK(r.write("rover", 1700000001, binary, 0)); // empty: no record
    const uint8_t text[] = {'$', 'G'};
    CHECK(r.write("rover", 1700000001.25, text, 2));
    // visible at once, without closing
    std::ifstream in(path, std::ios::binary);
    std::string content((std::istreambuf_iterator<char>(in)), {});
    CHECK(content ==
          std::string("1700000000.500000 dab 4\n\xD3\x00\n\xFF", 28) +
              "1700000001.250000 rover 2\n$G");
    CHECK(r.bytes() == content.size());
  }
  app::Recorder again;
  CHECK_THROWS(again.open(path)); // never overwritten
  CHECK_THROWS(again.open(dir + "/missing/run.rec"));
  CHECK_FALSE(again.active());
  std::ifstream kept(path);
  CHECK(kept.peek() == '1');
  unlink(path.c_str());
  rmdir(dir.c_str());
}
