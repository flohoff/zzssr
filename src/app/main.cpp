/// \file
/// zzssr: connects a DAB receiver and a GNSS receiver to the library.
///
/// wradio delivers the correction stream through a unix socket, the GNSS
/// receiver hangs on a serial port. One thread waits for both with poll(),
/// hands the data to the engine and writes the engine's corrections back to
/// the receiver. Everything platform specific lives in this directory; the
/// library knows none of it.

#include "app/console.hpp"
#include "app/links.hpp"
#include "app/recorder.hpp"
#include "lib/engine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <memory>

#include <getopt.h>
#include <poll.h>

namespace {

#ifdef ZZSSR_WITH_SPARTN
#define SPARTN_USAGE                                                           \
  R"(  --spartn             SPARTN instead of RTCM for receivers that take it
                       (u-blox ZED-X20P); the others still get RTCM
  --spartn-debug       log what is sent and what the receiver makes of it
                       (enables UBX-RXM-COR and UBX-NAV-SIG on USB)
  --spartn-debug-raw   log every SPARTN frame sent as hex
  --spartn-dump FILE   write the SPARTN frames sent to FILE
  --spartn-zero        send all orbit, clock and bias values as zero (test)
  --spartn-no-atmosphere
                       send orbit, clock and bias only (test)
  --spartn-gad-only    send the area definition without atmosphere (test)
  --spartn-no-gad      send the atmosphere without area definition (test)
  --spartn-empty-hpac  send atmosphere messages without content (test)
  --spartn-no-ionosphere
  --spartn-no-troposphere
                       leave that part out of the atmosphere (test)
  --spartn-offset S    epoch of the corrections from the GGA, not positive [0]
  --spartn-continuity S
                       continuity assumed for corrections at start [0]
  --spartn-siou N      solution issue of update, 0..511 [0]
  --spartn-area N      area ID, 0..255 [0]
  --spartn-aiou N      area issue of update at the start, 0..15 [0]
  --spartn-atmosphere-interval S
                       seconds between area and atmosphere messages, 0 = every
                       epoch [10]
  --spartn-atmosphere-lag S
                       stamp area and atmosphere S seconds before the epoch [0]
  --spartn-nodes N     grid points per side of the area, 2..8 [5]
  --spartn-constant    atmosphere polynomials with a constant only (test)
  --spartn-ure N       user range error of the satellites, 0..7 [2]
  --spartn-ionosphere-quality N
  --spartn-troposphere-quality N
                       quality indicators of the atmosphere, 0..15 / 0..7 [5/3]
  --spartn-solution N  solution id in the frame header, 0..127 [1]
  --spartn-processor N processor id in the frame header, 0..15 [0]
  --spartn-spacing D   grid node spacing of the area, 0.1..3.2 degrees [0.2]
)"
#else
#define SPARTN_USAGE ""
#endif

const char *const kUsage =
    R"(usage: zzssr --antex FILE [options]
  --dab PATH           unix socket wradio connects to [/sapos/dab]
  --receiver ADDRESS   serial device or tcp:host:port [/dev/ttyUSB0]
  --baud N             serial speed [115200]
  --no-send            write nothing to the receiver (implies --no-setup)
  --rate HZ            position reports per second: 1, 2, 5, 10 or 20
  --gnss LIST          systems to track and correct, others are disabled, e.g.
                       gps,glonass,galileo,beidou,qzss
  --serve [HOST:]PORT  pass the receiver's data on to TCP clients; HOST
                       defaults to 127.0.0.1, 0.0.0.0 allows all
  --no-setup           neither identify nor configure the receiver
)" SPARTN_USAGE R"(  --antex FILE         satellite antennas (igs20.atx)
  --datum FILE         datum definitions [)" ZZSSR_DATUM_FILE R"(]
  --ssr-datum NAME     frame of the corrections [ITRF20]
  --ref-datum NAME     frame of the positions [ETRF_R2025]
  --elevation DEG      lowest satellite elevation [3]
  --log-level LEVEL    debug, info, warning or error [info]
  --log-file FILE      append the log to FILE instead of stderr
  --record FILE        record both input streams into a new file
  --status SECONDS     interval of the state report, 0 = never [10]
)";

volatile std::sig_atomic_t stop = 0;

/// A receiver link without data for this long is reopened [s]. Covers failures
/// that report no error, such as a dead network connection.
constexpr double kReceiverSilence = 15;
/// Pause before the receiver is opened again [s].
constexpr double kReopen = 2;

/// Wall clock time for recordings [s since 1970].
double wallClock() {
  return std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

double monotonic() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

struct Options {
  std::string dab = "/sapos/dab", receiver = "/dev/ttyUSB0";
  int baud = 115200;
  bool send = true;
  bool spartn = false;
  bool spartnDebug = false;
  bool spartnDebugRaw = false;
  std::string spartnDump;
  bool spartnZero = false, spartnNoAtmosphere = false;
  bool spartnNoIonosphere = false, spartnNoTroposphere = false;
  bool spartnGadOnly = false, spartnNoGad = false, spartnEmptyHpac = false;
  double spartnOffset = 0, spartnContinuity = 0;
  int spartnSiou = 0, spartnArea = 0, spartnAiou = 0;
  double spartnSpacing = 0.2;
  int spartnNodes = 5;
  bool spartnConstant = false;
  int spartnUre = 2, spartnIonoQuality = 5, spartnTropoQuality = 3;
  int spartnSolution = 1, spartnProcessor = 0;
  double spartnAtmosphereInterval = 10;
  double spartnAtmosphereLag = 0;
  zzssr::ReceiverSettings setup;
  std::string antex, datum, ssrDatum = "ITRF20", refDatum = "ETRF_R2025";
  double elevation = 3;
  zzssr::Severity level = zzssr::Severity::Info;
  std::string logFile, record, serve;
  double status = 10;
};

/// A number that uses the whole text.
std::optional<double> number(const char *text) {
  char *end = nullptr;
  double v = std::strtod(text, &end);
  if (end == text || *end || !std::isfinite(v))
    return std::nullopt;
  return v;
}

/// Option codes of the long-only options, above the range of characters.
enum LongOnly : int {
  kUre = 1000,
  kIonoQuality,
  kTropoQuality,
  kSolution,
  kProcessor
};

std::optional<Options> parse(int argc, char **argv) {
  static const option names[] = {
      {"dab", required_argument, nullptr, 'd'},
      {"receiver", required_argument, nullptr, 'r'},
      {"baud", required_argument, nullptr, 'b'},
      {"no-send", no_argument, nullptr, 'n'},
      {"rate", required_argument, nullptr, 'H'},
      {"gnss", required_argument, nullptr, 'g'},
      {"no-setup", no_argument, nullptr, 'N'},
      {"spartn", no_argument, nullptr, 'P'},
      {"spartn-debug", no_argument, nullptr, 'Q'},
      {"spartn-debug-raw", no_argument, nullptr, 'Y'},
      {"spartn-dump", required_argument, nullptr, 'T'},
      {"spartn-zero", no_argument, nullptr, 'Z'},
      {"spartn-no-atmosphere", no_argument, nullptr, 'W'},
      {"spartn-gad-only", no_argument, nullptr, 'B'},
      {"spartn-no-gad", no_argument, nullptr, 'C'},
      {"spartn-empty-hpac", no_argument, nullptr, 'E'},
      {"spartn-no-ionosphere", no_argument, nullptr, 'J'},
      {"spartn-no-troposphere", no_argument, nullptr, 'L'},
      {"spartn-offset", required_argument, nullptr, 'O'},
      {"spartn-continuity", required_argument, nullptr, 'K'},
      {"spartn-siou", required_argument, nullptr, 'I'},
      {"spartn-area", required_argument, nullptr, 'A'},
      {"spartn-aiou", required_argument, nullptr, 'G'},
      {"spartn-spacing", required_argument, nullptr, 'M'},
      {"spartn-nodes", required_argument, nullptr, 'X'},
      {"spartn-constant", no_argument, nullptr, 'F'},
      {"spartn-ure", required_argument, nullptr, kUre},
      {"spartn-ionosphere-quality", required_argument, nullptr, kIonoQuality},
      {"spartn-troposphere-quality", required_argument, nullptr, kTropoQuality},
      {"spartn-solution", required_argument, nullptr, kSolution},
      {"spartn-processor", required_argument, nullptr, kProcessor},
      {"spartn-atmosphere-interval", required_argument, nullptr, 'U'},
      {"spartn-atmosphere-lag", required_argument, nullptr, 'V'},
      {"antex", required_argument, nullptr, 'a'},
      {"datum", required_argument, nullptr, 'D'},
      {"ssr-datum", required_argument, nullptr, 'S'},
      {"ref-datum", required_argument, nullptr, 'R'},
      {"elevation", required_argument, nullptr, 'e'},
      {"log-level", required_argument, nullptr, 'l'},
      {"log-file", required_argument, nullptr, 'f'},
      {"status", required_argument, nullptr, 's'},
      {"record", required_argument, nullptr, 'w'},
      {"serve", required_argument, nullptr, 't'},
      {"help", no_argument, nullptr, 'h'},
      {nullptr, 0, nullptr, 0}};
  Options o;
  int c;
  while ((c = getopt_long(argc, argv, "h", names, nullptr)) != -1) {
    std::optional<double> v;
    if (c == 'b' || c == 'e' || c == 's' || c == 'H' || c == 'K') {
      v = number(optarg);
      if (!v || *v < 0)
        return std::nullopt;
    }
    switch (c) {
    case 'd':
      o.dab = optarg;
      break;
    case 'r':
      o.receiver = optarg;
      break;
    case 'b':
      o.baud = static_cast<int>(*v);
      break;
    case 'n':
      o.send = false;
      break;
    case 'H':
      if (*v != 1 && *v != 2 && *v != 5 && *v != 10 && *v != 20)
        return std::nullopt;
      o.setup.positionRate = static_cast<int>(*v);
      break;
    case 'g': {
      auto systems = app::parseSystems(optarg);
      if (!systems)
        return std::nullopt;
      o.setup.selectSystems = true;
      o.setup.systems = *systems;
      break;
    }
    case 'N':
      o.setup.enabled = false;
      break;
    case 'P':
      o.spartn = true;
      break;
    case 'Q':
      o.spartnDebug = true;
      break;
    case 'T':
      o.spartnDump = optarg;
      break;
    case 'Y':
      o.spartnDebugRaw = true;
      break;
    case 'Z':
      o.spartnZero = true;
      break;
    case 'W':
      o.spartnNoAtmosphere = true;
      break;
    case 'B':
      o.spartnGadOnly = true;
      break;
    case 'C':
      o.spartnNoGad = true;
      break;
    case 'E':
      o.spartnEmptyHpac = true;
      break;
    case 'J':
      o.spartnNoIonosphere = true;
      break;
    case 'L':
      o.spartnNoTroposphere = true;
      break;
    case 'O': {
      auto offset = number(optarg);
      if (!offset || *offset > 0)
        return std::nullopt;
      o.spartnOffset = *offset;
      break;
    }
    case 'K':
      o.spartnContinuity = *v;
      break;
    case kUre:
    case kIonoQuality:
    case kTropoQuality:
    case kSolution:
    case kProcessor: {
      static const struct {
        int option;
        double highest;
      } kLimits[] = {{kUre, 7},
                     {kIonoQuality, 15},
                     {kTropoQuality, 7},
                     {kSolution, 127},
                     {kProcessor, 15}};
      auto value = number(optarg);
      for (const auto &l : kLimits)
        if (l.option == c && (!value || *value < 0 || *value > l.highest ||
                              *value != std::floor(*value)))
          return std::nullopt;
      int n = static_cast<int>(*value);
      if (c == kUre)
        o.spartnUre = n;
      else if (c == kIonoQuality)
        o.spartnIonoQuality = n;
      else if (c == kTropoQuality)
        o.spartnTropoQuality = n;
      else if (c == kSolution)
        o.spartnSolution = n;
      else
        o.spartnProcessor = n;
      break;
    }
    case 'X': {
      auto nodes = number(optarg);
      if (!nodes || *nodes < 2 || *nodes > 8 || *nodes != std::floor(*nodes))
        return std::nullopt;
      o.spartnNodes = static_cast<int>(*nodes);
      break;
    }
    case 'F':
      o.spartnConstant = true;
      break;
    case 'V': {
      auto lag = number(optarg);
      if (!lag || *lag < 0 || *lag > 600)
        return std::nullopt;
      o.spartnAtmosphereLag = *lag;
      break;
    }
    case 'U': {
      auto interval = number(optarg);
      if (!interval || *interval < 0 || *interval > 600)
        return std::nullopt;
      o.spartnAtmosphereInterval = *interval;
      break;
    }
    case 'I':
    case 'A':
    case 'G':
    case 'M': {
      auto value = number(optarg);
      static const struct {
        char option;
        double lowest, highest;
      } kRanges[] = {
          {'I', 0, 511}, {'A', 0, 255}, {'G', 0, 15}, {'M', 0.1, 3.2}};
      for (const auto &r : kRanges)
        if (r.option == c &&
            (!value || *value < r.lowest || *value > r.highest))
          return std::nullopt;
      if (c == 'I')
        o.spartnSiou = static_cast<int>(*value);
      else if (c == 'A')
        o.spartnArea = static_cast<int>(*value);
      else if (c == 'G')
        o.spartnAiou = static_cast<int>(*value);
      else
        o.spartnSpacing = *value;
      break;
    }
    case 'a':
      o.antex = optarg;
      break;
    case 'D':
      o.datum = optarg;
      break;
    case 'S':
      o.ssrDatum = optarg;
      break;
    case 'R':
      o.refDatum = optarg;
      break;
    case 'e':
      o.elevation = *v;
      break;
    case 'l': {
      auto level = app::parseSeverity(optarg);
      if (!level)
        return std::nullopt;
      o.level = *level;
      break;
    }
    case 'f':
      o.logFile = optarg;
      break;
    case 'w':
      o.record = optarg;
      break;
    case 't':
      o.serve = optarg;
      break;
    case 's':
      o.status = *v;
      break;
    default:
      return std::nullopt;
    }
  }
  if (optind != argc || o.antex.empty())
    return std::nullopt;
  // only needed to transform between frames
  if (o.datum.empty() && o.ssrDatum != o.refDatum)
    o.datum = ZZSSR_DATUM_FILE;
  return o;
}

int run(const Options &o, app::StreamLogger &log) {
  using zzssr::Severity;
  std::ifstream antex(o.antex);
  if (!antex)
    throw std::runtime_error("cannot open " + o.antex);
  std::ifstream datum;
  zzssr::Config config;
  config.antennas = &antex;
  if (!o.datum.empty()) {
    datum.open(o.datum);
    if (!datum)
      throw std::runtime_error("cannot open " + o.datum);
    config.datums = &datum;
  }
  config.ssrDatum = o.ssrDatum;
  config.refDatum = o.refDatum;
  config.elevationMask = o.elevation * 3.14159265358979323846 / 180;

  config.receiver = o.setup;
  config.receiver.spartnReset = o.spartn;
  config.receiver.spartnDebug = o.spartnDebug;
  config.spartnDebug = o.spartnDebug;
  config.spartnDebugRaw = o.spartnDebugRaw;
  config.spartnDump = o.spartnDump;
  config.spartnZero = o.spartnZero;
  config.spartnNoAtmosphere = o.spartnNoAtmosphere;
  config.spartnNoIonosphere = o.spartnNoIonosphere;
  config.spartnGadOnly = o.spartnGadOnly;
  config.spartnNoGad = o.spartnNoGad;
  config.spartnEmptyHpac = o.spartnEmptyHpac;
  config.spartnNoTroposphere = o.spartnNoTroposphere;
  config.spartnEpochOffset = o.spartnOffset;
  config.spartnContinuity = o.spartnContinuity;
  config.spartnSiou = o.spartnSiou;
  config.spartnArea = o.spartnArea;
  config.spartnAiou = o.spartnAiou;
  config.spartnSpacing = o.spartnSpacing;
  config.spartnNodes = o.spartnNodes;
  config.spartnConstant = o.spartnConstant;
  config.spartnUre = o.spartnUre;
  config.spartnIonoQuality = o.spartnIonoQuality;
  config.spartnTropoQuality = o.spartnTropoQuality;
  config.spartnSolution = o.spartnSolution;
  config.spartnProcessor = o.spartnProcessor;
  config.spartnAtmosphereInterval = o.spartnAtmosphereInterval;
  config.spartnAtmosphereLag = o.spartnAtmosphereLag;
  config.spartn = o.spartn;
  if (!o.send)
    config.receiver.enabled = false;

  app::ReceiverLink receiver(o.receiver, o.baud);
  bool dropping = false;
  zzssr::Engine engine(config, log, [&](const uint8_t *data, size_t size) {
    if (!o.send)
      return;
    bool dropped = !receiver.send(data, size);
    if (dropped && !dropping)
      log.log(Severity::Warning, "receiver", "cannot send, data dropped");
    dropping = dropped;
  });
  app::UnixListener dab(o.dab);
  std::unique_ptr<app::TcpServer> server;
  if (!o.serve.empty()) {
    server = std::make_unique<app::TcpServer>(o.serve);
    log.log(Severity::Info, "serve", "receiver data on TCP " + o.serve);
  }
  auto serving = [&](const std::vector<std::string> &notes) {
    for (const std::string &note : notes)
      log.log(Severity::Info, "serve", note);
  };
  app::Recorder recorder;
  if (!o.record.empty()) {
    recorder.open(o.record);
    log.log(Severity::Info, "record", "recording input to " + o.record);
  }
  auto record = [&](const char *stream, const uint8_t *data, size_t size) {
    if (!recorder.write(stream, wallClock(), data, size))
      log.log(Severity::Error, "record", "writing failed, recording stopped");
  };
  log.log(Severity::Info, "dab", "waiting for wradio on " + o.dab);
  if (!o.send)
    log.log(Severity::Warning, "receiver", "--no-send: nothing is written");

  double retry = 0, report = monotonic() + o.status, lastData = 0;
  std::string lastError;
  bool connected = false; // the receiver link is open
  bool silent = false;    // reopened for lack of data, none since
  uint8_t buffer[4096];
  std::vector<pollfd> watch;
  while (!stop) {
    double now = monotonic();
    // The link can close on reading or writing: unplugged, or the connection
    // broke. It is then opened again until that succeeds.
    if (connected && receiver.fd() < 0) {
      log.log(Severity::Warning, "receiver", "connection lost, reconnecting");
      connected = false;
      retry = now + kReopen;
    }
    if (connected && now - lastData > kReceiverSilence) {
      log.log(silent ? Severity::Debug : Severity::Warning, "receiver",
              "no data, reopening");
      silent = true;
      receiver.close();
      connected = false;
      retry = now;
    }
    if (!connected && now >= retry) {
      std::string error = receiver.open();
      if (error.empty()) {
        log.log(silent ? Severity::Debug : Severity::Info, "receiver",
                "opened " + o.receiver);
        connected = true;
        lastData = now;
        engine.receiverConnected(now);
      } else if (error != lastError) { // say it once, then retry quietly
        log.log(Severity::Error, "receiver", error);
      }
      lastError = error;
      retry = now + kReopen;
    }

    watch = {
        {dab.listenFd(), POLLIN, 0},
        {dab.clientFd(), POLLIN, 0}, // ignored by poll() while -1
        {receiver.fd(),
         static_cast<short>(POLLIN | (receiver.writePending() ? POLLOUT : 0)),
         0}};
    if (server)
      server->watch(watch);
    double wait = 0.2;
    if (auto deadline = engine.nextDeadline())
      wait = std::clamp(*deadline - now, 0.0, wait);
    if (::poll(watch.data(), watch.size(),
               static_cast<int>(std::ceil(wait * 1000))) < 0)
      continue; // a signal
    now = monotonic();

    if (watch[1].revents) {
      size_t n = dab.read(buffer, sizeof buffer);
      record("dab", buffer, n);
      engine.correctionInput(buffer, n, now);
      if (dab.clientFd() < 0)
        log.log(Severity::Warning, "dab", "wradio disconnected");
    }
    if (watch[0].revents && dab.accept())
      log.log(Severity::Info, "dab", "wradio connected");
    if (watch[2].revents & POLLOUT)
      receiver.flush();
    if (watch[2].revents & (POLLIN | POLLERR | POLLHUP)) {
      size_t n = receiver.read(buffer, sizeof buffer);
      record("rover", buffer, n);
      engine.receiverInput(buffer, n, now);
      if (server && n)
        serving(server->send(buffer, n));
      if (n) {
        lastData = now;
        silent = false;
      }
    }

    if (server)
      serving(server->handle(watch.data() + 3, watch.size() - 3));

    engine.poll(now);
    if (o.status > 0 && now >= report) {
      for (const std::string &line : app::describe(engine.state(now)))
        log.log(Severity::Info, "status", line);
      if (server)
        log.log(Severity::Info, "status",
                "serve     " + std::to_string(server->clients()) + " clients");
      if (recorder.active())
        log.log(Severity::Info, "status",
                "recorded  " + std::to_string(recorder.bytes()) + " bytes");
      report = now + o.status;
    }
  }
  log.log(Severity::Info, "output", "stopping");
  return 0;
}

} // namespace

int main(int argc, char **argv) {
  std::optional<Options> options = parse(argc, argv);
  if (!options) {
    std::fputs(kUsage, stderr);
    return 2;
  }
  std::FILE *out = stderr;
  if (!options->logFile.empty()) {
    out = std::fopen(options->logFile.c_str(), "a");
    if (!out) {
      std::perror(options->logFile.c_str());
      return 1;
    }
  }
  std::signal(SIGINT, [](int) { stop = 1; });
  std::signal(SIGTERM, [](int) { stop = 1; });
  std::signal(SIGPIPE, SIG_IGN);
  app::StreamLogger log(options->level, out);
  log.log(zzssr::Severity::Info, "start", "zz-ssr by Florian Lohoff <f@zz.de>");
  try {
    return run(*options, log);
  } catch (const std::exception &e) {
    log.log(zzssr::Severity::Error, "start", e.what());
    return 1;
  }
}
