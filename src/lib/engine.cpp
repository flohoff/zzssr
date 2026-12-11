#include "lib/engine.hpp"

#include "convert/converter.hpp"
#include "receiver/setup.hpp"
#include "ssrz/frame.hpp"
#include "ssrz/signals.hpp"

#include "receiver/ubx_monitor.hpp"
#ifdef ZZSSR_WITH_SPARTN
#include "spartn/debug.hpp"
#include "spartn/generator.hpp"
#endif

#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <deque>
#include <fstream>
#include <set>
#include <stdexcept>

namespace zzssr {

namespace {

constexpr double kDegrees = 180 / 3.14159265358979323846;
/// Silence after which an input is considered dead [s].
constexpr double kDabTimeout = 15, kReceiverTimeout = 5;
/// A silence after which the receiver is set up again [s]. A restart takes at
/// least this long; GGA arrives every second or more often.
constexpr double kSetupSilence = 3;
/// Age at which the receiver's position is no longer current [s].
constexpr double kRoverTimeout = 5;
/// Output counts as active if an epoch was sent this recently [s].
constexpr double kOutputTimeout = 5;
/// An epoch that could not be sent this long after it was due is dropped [s].
constexpr double kLate = 2;
/// Corrections older than this are not usable [s].
constexpr double kMaxAge = 120;

/// printf into a string.
std::string format(const char *pattern, ...) {
  char text[256];
  va_list arguments;
  va_start(arguments, pattern);
  std::vsnprintf(text, sizeof text, pattern, arguments);
  va_end(arguments);
  return text;
}

const char *qualityName(int quality) {
  switch (quality) {
  case 0:
    return "no fix";
  case 1:
    return "autonomous";
  case 2:
    return "differential";
  case 4:
    return "RTK fixed";
  case 5:
    return "RTK float";
  default:
    return "other";
  }
}

double age(const std::optional<double> &since, double now) {
  return since ? now - *since : -1;
}

} // namespace

struct Engine::Impl {
  Logger &logger;
  Output output;
  double outputDelay;
  std::unique_ptr<osr::SatelliteAntennas> antennas;
  std::unique_ptr<convert::Converter> converter;
#ifdef ZZSSR_WITH_SPARTN
  std::unique_ptr<spartn::Generator> spartn;
#endif
  bool spartnSent = false;                       ///< the receiver gets SPARTN
  std::unique_ptr<receiver::UbxMonitor> monitor; ///< with spartnDebug
  double spartnOffset = 0, spartnContinuity = 0; ///< as configured
  std::ofstream dump;                            ///< frames as sent
  bool rawDebug = false;                         ///< frames as hex
  double issueLogged = -1e9;                     ///< last issue number log

  ssrz::FrameParser frames;
  io::LineSplitter lines;
  receiver::Setup setup;

  // --- bookkeeping for state() ----------------------------------------------
  std::optional<double> dabSeen, receiverSeen, roverSeen, outputSeen;
  InputState dab, receiver;
  /// Reception time of the last message per SSRZ message number.
  std::array<std::optional<double>, 32> received{};
  std::set<int> grids;
  uint64_t messages = 0, pending = 0, errors = 0;
  RoverState rover;
  OutputState sent;
  /// When the stream last stated the time; GPS time runs on from there.
  std::optional<double> timeSeen;
  std::array<int, ssrz::BDS + 1> sentPerSystem{}; ///< by ssrz::Gnss

  /// A GGA waiting for its output time.
  struct Due {
    double time;
    io::GgaFix fix;
  };
  std::deque<Due> due;
  std::optional<double> lastQueued; ///< UTC time of day of the last GGA used

  /// The state at the previous check, to report changes.
  State previous;
  std::optional<double> checked;

  Impl(const Config &config, Logger &log, Output out)
      : logger(log), output(std::move(out)), outputDelay(config.outputDelay),
        setup(config.receiver, log, output) {
    spartnOffset = config.spartnEpochOffset;
    rawDebug = config.spartnDebugRaw;
    if (!config.spartnDump.empty()) {
      dump.open(config.spartnDump, std::ios::binary | std::ios::trunc);
      if (!dump)
        throw std::runtime_error("cannot write " + config.spartnDump);
    }
    if (config.spartnZero)
      note(Severity::Warning, "output",
           "SPARTN corrections are sent as zero (--spartn-zero)");
    if (config.spartnNoIonosphere || config.spartnNoTroposphere)
      note(Severity::Warning, "output",
           std::string("SPARTN atmosphere without the ") +
               (config.spartnNoIonosphere ? "ionosphere" : "") +
               (config.spartnNoIonosphere && config.spartnNoTroposphere
                    ? " and the "
                    : "") +
               (config.spartnNoTroposphere ? "troposphere" : ""));
    if (config.spartnConstant)
      note(Severity::Warning, "output",
           "SPARTN atmosphere with constant polynomials only");
    if (config.spartnGadOnly)
      note(Severity::Warning, "output", "SPARTN area definition only");
    if (config.spartnNoGad)
      note(Severity::Warning, "output", "SPARTN without area definition");
    if (config.spartnEmptyHpac)
      note(Severity::Warning, "output", "SPARTN atmosphere without content");
    if (config.spartnNoAtmosphere)
      note(Severity::Warning, "output",
           "SPARTN without area and atmosphere (--spartn-no-atmosphere)");
    spartnContinuity = config.spartnContinuity;
    convert::DatumTransform datum;
    if (config.ssrDatum != config.refDatum) {
      if (!config.datums)
        throw std::runtime_error("datum definitions required for " +
                                 config.refDatum + " -> " + config.ssrDatum);
      auto found = convert::findDatum(convert::parseDatumFile(*config.datums),
                                      config.refDatum, config.ssrDatum);
      if (!found)
        throw std::runtime_error("no datum transformation between " +
                                 config.refDatum + " and " + config.ssrDatum);
      datum = *found;
    }
    convert::ConverterOptions options;
    options.stationOffset = config.stationOffset;
    options.epochOffset =
        config.spartn ? config.spartnEpochOffset : config.epochOffset;
    options.observation.elevationMask = config.elevationMask;
    if (config.receiver.selectSystems) {
      const GnssSelection &g = config.receiver.systems;
      for (auto [sys, wanted] : {std::pair{ssrz::GPS, g.gps},
                                 {ssrz::GLO, g.glonass},
                                 {ssrz::GAL, g.galileo},
                                 {ssrz::BDS, g.beidou}})
        if (!wanted)
          options.observation.excluded |= 1u << sys;
    }
    if (config.antennas) {
      antennas = std::make_unique<osr::SatelliteAntennas>();
      antennas->read(*config.antennas);
      options.observation.antennas = antennas.get();
      note(Severity::Info, "output",
           format("%zu satellite antenna patterns", antennas->size()));
    } else {
      note(Severity::Warning, "output",
           "no satellite antenna patterns: carrier phases will be off by "
           "decimetres");
    }
    if ((config.spartnDebug || config.spartnDebugRaw) && !config.spartn)
      throw std::runtime_error("--spartn-debug and --spartn-debug-raw need "
                               "--spartn");
    if (config.spartnDebug)
      monitor = std::make_unique<receiver::UbxMonitor>();
    converter = std::make_unique<convert::Converter>(datum, options);
#ifdef ZZSSR_WITH_SPARTN
    if (config.spartn) {
      spartn::GeneratorOptions generator;
      generator.initialContinuity = config.spartnContinuity;
      generator.siou = config.spartnSiou;
      generator.areaId = config.spartnArea;
      generator.aiou = config.spartnAiou;
      generator.spacing = config.spartnSpacing;
      generator.nodes = config.spartnNodes;
      generator.ure = config.spartnUre;
      generator.ionosphereQuality = config.spartnIonoQuality;
      generator.troposphereQuality = config.spartnTropoQuality;
      generator.solutionId = config.spartnSolution;
      generator.processorId = config.spartnProcessor;
      generator.gradient = !config.spartnConstant;
      generator.zero = config.spartnZero;
      generator.atmosphereInterval = config.spartnAtmosphereInterval;
      generator.atmosphereLag = config.spartnAtmosphereLag;
      generator.hpac = !config.spartnGadOnly;
      generator.gad = !config.spartnNoGad;
      generator.emptyHpac = config.spartnEmptyHpac;
      generator.ionosphere = !config.spartnNoIonosphere;
      generator.troposphere = !config.spartnNoTroposphere;
      generator.atmosphere = !config.spartnNoAtmosphere;
      spartn = std::make_unique<spartn::Generator>(
          converter->corrections(), converter->ephemerides(), generator);
    }
#else
    if (config.spartn)
      throw std::runtime_error("this build has no SPARTN support");
#endif
  }

  void note(Severity severity, const char *source, const std::string &text) {
    if (logger.wants(severity))
      logger.log(severity, source, text);
  }

  // --- DAB ------------------------------------------------------------------

  void payload(const std::vector<uint8_t> &data, double now) {
    ++dab.frames;
    bool hadTime = converter->corrections().reference().has_value();
    bool hadMetadata = converter->decoder().metadata().iod >= 0;
    convert::Converter::Input in = converter->input(data);
    if (in.ssrz && std::holds_alternative<ssrz::TimeTag>(in.ssrz->message))
      timeSeen = now;
    if (!hadTime && converter->corrections().reference()) {
      const gnss::GpsTime &t = *converter->corrections().reference();
      note(
          Severity::Info, "ssr",
          format("time received: GPS week %d, second %.0f", t.week(), t.tow()));
    }
    if (in.ephemerides)
      note(Severity::Debug, "ssr",
           format("%d new broadcast ephemerides", in.ephemerides));
    if (!in.ssrz)
      return;
    const ssrz::Result &r = *in.ssrz;
    if (r.status == ssrz::Result::PENDING) {
      ++pending;
      note(Severity::Debug, "ssr",
           format("ZM%03d waiting: %s", r.number, r.error.c_str()));
      return;
    }
    if (r.status == ssrz::Result::ERROR) {
      ++errors;
      note(Severity::Warning, "ssr",
           format("ZM%03d not decoded: %s", r.number, r.error.c_str()));
      return;
    }
    ++messages;
    if (r.number >= 0 && r.number < static_cast<int>(received.size()))
      received[r.number] = now;
    note(Severity::Debug, "ssr", format("ZM%03d decoded", r.number));
    if (!hadMetadata && converter->decoder().metadata().iod >= 0)
      note(Severity::Info, "ssr", "metadata received");
    if (const auto *update = std::get_if<ssrz::GridUpdate>(&r.message))
      for (int id : update->ids)
        if (grids.insert(id).second)
          note(Severity::Info, "ssr", format("grid %d received", id));
  }

  // --- receiver -------------------------------------------------------------

  void gga(const io::GgaFix &fix, double now) {
    ++receiver.frames;
    if (!roverSeen || fix.quality != rover.quality)
      note(Severity::Info, "receiver",
           format("position: %s", qualityName(fix.quality)));
    roverSeen = now;
    rover.quality = fix.quality;
    rover.latitude = fix.position.lat * kDegrees;
    rover.longitude = fix.position.lon * kDegrees;
    rover.height = fix.position.height;
    rover.utc = fix.timeOfDay;
    rover.satellites = fix.satellites;
    rover.hdop = fix.hdop;
    rover.correctionAge = fix.correctionAge;
    // One correction epoch per whole second, however fast the receiver
    // reports and even if it repeats sentences.
    if (fix.quality == 0 || fix.timeOfDay != std::floor(fix.timeOfDay) ||
        (lastQueued && *lastQueued == fix.timeOfDay))
      return;
    lastQueued = fix.timeOfDay;
    due.push_back({now + outputDelay, fix});
  }

  void epoch(const Due &d, double now) {
    bool hadStation = converter->station().has_value();
    std::optional<convert::Epoch> e = converter->rover(d.fix);
    if (!hadStation && converter->station()) {
      gnss::LatLonHeight p = gnss::toGeodetic(*converter->station());
      sent.stationSet = true;
      sent.stationLatitude = p.lat * kDegrees;
      sent.stationLongitude = p.lon * kDegrees;
      sent.stationHeight = p.height;
      note(Severity::Info, "output",
           format("virtual reference station at %.7f %.7f %.2f",
                  sent.stationLatitude, sent.stationLongitude,
                  sent.stationHeight));
    }
    if (!e)
      return;
    const convert::BuildStats &s = e->stats;
    sent.noCorrections = s.noCorrections;
    sent.noEphemeris = s.noEphemeris;
    sent.belowMask = s.belowMask;
    sent.noAtmosphere = s.noAtmosphere;
    // a station description without observations is of no use
    if (e->observations.empty())
      return;
    const std::vector<uint8_t> *bytes = &e->rtcm;
#ifdef ZZSSR_WITH_SPARTN
    std::vector<uint8_t> frames;
    if (spartn) {
      // RTCM must not reach a receiver that turns out to take SPARTN: wait
      // until it is known what it is
      using State = ReceiverInfo::Setup;
      State state = setup.info().setup;
      if (state == State::Detecting || state == State::Configuring ||
          state == State::Retrying)
        return;
    }
    if (spartn && acceptsSpartn(setup.info())) {
      if (!spartnSent) {
        spartnSent = true;
        note(Severity::Info, "output",
             format("sending SPARTN to the %s receiver, epoch %+.1f s from the "
                    "GGA, continuity %.0f s assumed",
                    setup.info().model.c_str(), spartnOffset,
                    spartnContinuity));
      }
      frames = spartn->epoch(*e, d.fix.position);
      if (dump.is_open()) {
        dump.write(reinterpret_cast<const char *>(frames.data()),
                   static_cast<std::streamsize>(frames.size()));
        dump.flush();
      }
      if (rawDebug)
        for (const std::string &line : spartn::hexdump(frames))
          note(Severity::Info, "spartn", "raw " + line);
      if (monitor) {
        for (const std::string &line : spartn::describe(frames))
          note(Severity::Info, "spartn", "sent " + line);
        if (now - issueLogged >= receiver::UbxMonitor::kInterval) {
          issueLogged = now;
          std::string list;
          for (const auto &[sat, iod] : spartn->issued())
            list += " " + ssrz::satName(sat) + "=" + std::to_string(iod);
          note(Severity::Info, "spartn",
               "sent ephemeris issue numbers:" + list);
        }
      }
      // satellites the receiver cannot use are not worth an RTCM fallback
      if (frames.empty())
        return;
      bytes = &frames;
    }
#endif
    output(bytes->data(), bytes->size());
    outputSeen = now;
    ++sent.epochs;
    sent.bytes += bytes->size();
    sent.week = e->time.week();
    sent.timeOfWeek = e->time.tow();
    sent.satellites = static_cast<int>(e->observations.size());
    sentPerSystem = {};
    for (const convert::SatelliteObservation &o : e->observations)
      ++sentPerSystem[o.sat.sys];
    note(Severity::Debug, "output",
         format("epoch %.0f: %d GPS, %d GLONASS, %d Galileo, %d BeiDou, "
                "%zu bytes",
                sent.timeOfWeek, sentPerSystem[ssrz::GPS],
                sentPerSystem[ssrz::GLO], sentPerSystem[ssrz::GAL],
                sentPerSystem[ssrz::BDS], bytes->size()));
  }

  // --- state ----------------------------------------------------------------

  PartState part(bool expected, int number, double now) const {
    PartState p;
    p.expected = expected;
    p.age = age(received[number], now);
    p.current = p.age >= 0 && p.age <= kMaxAge;
    return p;
  }

  void systemState(int sys, SystemState &s, double now) const {
    const auto &reference = converter->corrections().reference();
    if (!reference || !timeSeen)
      return;
    gnss::GpsTime time = reference->plus(now - *timeSeen);
    for (const ssrz::SatId &sat : converter->corrections().satellites()) {
      if (sat.sys != sys)
        continue;
      // the newest set, which may start a little after the estimated time
      const auto &sets = converter->corrections().lowRates(sat);
      if (sets.empty() || time.since(sets.back().time) > kMaxAge)
        continue;
      const osr::LowRateEntry *low = &sets.back();
      ++s.corrected;
      if (converter->ephemerides().find(sat, low->data.iod, low->iodBits))
        ++s.withEphemeris;
    }
  }

  State state(double now) const {
    State s;
    s.dab = dab;
    s.dab.age = age(dabSeen, now);
    s.dab.alive = dabSeen && now - *dabSeen <= kDabTimeout;
    s.dab.errors = frames.badCrc();
    s.device = setup.info();
    s.receiver = receiver;
    s.receiver.age = age(receiverSeen, now);
    s.receiver.alive = receiverSeen && now - *receiverSeen <= kReceiverTimeout;

    SsrState &c = s.ssr;
    const ssrz::Metadata &m = converter->decoder().metadata();
    c.timeKnown = converter->corrections().reference().has_value();
    c.metadata = m.iod >= 0;
    c.satelliteGroups = converter->decoder().groups() != nullptr;
    c.grids = static_cast<int>(grids.size());
    // the index is the SSRZ message number
    c.highRate = part(m.highRate.has_value(), 1, now);
    c.lowRate = part(m.lowRate.has_value(), 2, now);
    c.griddedIono = part(m.gridIono.has_value(), 3, now);
    c.griddedTropo = part(m.gridTropo.has_value(), 4, now);
    c.regionalIono = part(m.regIono.has_value(), 5, now);
    c.globalIono = part(m.vtec.has_value(), 6, now);
    c.regionalTropo = part(m.regTropo.has_value(), 7, now);
    c.messages = messages;
    c.pending = pending;
    c.errors = errors;
    c.complete = c.timeKnown && c.metadata && c.satelliteGroups &&
                 c.lowRate.current &&
                 ((!m.gridIono && !m.gridTropo) || c.grids > 0);
    for (const PartState *p :
         {&c.highRate, &c.lowRate, &c.griddedIono, &c.griddedTropo,
          &c.regionalIono, &c.globalIono, &c.regionalTropo})
      c.complete = c.complete && (!p->expected || p->current);

    systemState(ssrz::GPS, s.gps, now);
    systemState(ssrz::GLO, s.glonass, now);
    systemState(ssrz::GAL, s.galileo, now);
    systemState(ssrz::BDS, s.beidou, now);

    s.rover = rover;
    s.rover.age = age(roverSeen, now);
    s.rover.known = roverSeen && now - *roverSeen <= kRoverTimeout;
    if (!s.rover.known)
      s.rover.quality = 0;

    s.output = sent;
    s.output.age = age(outputSeen, now);
    s.output.active = outputSeen && now - *outputSeen <= kOutputTimeout;
    if (s.output.active) {
      s.gps.sent = sentPerSystem[ssrz::GPS];
      s.glonass.sent = sentPerSystem[ssrz::GLO];
      s.galileo.sent = sentPerSystem[ssrz::GAL];
      s.beidou.sent = sentPerSystem[ssrz::BDS];
    }

    // Corrections stay usable for a while after DAB reception is lost, so
    // active output ranks above missing input.
    if (s.output.active)
      s.stage = s.rover.quality == 4   ? Stage::RtkFixed
                : s.rover.quality == 5 ? Stage::RtkFloat
                                       : Stage::Sending;
    else if (!s.dab.alive)
      s.stage = Stage::NoCorrectionInput;
    else if (!s.receiver.alive)
      s.stage = Stage::NoReceiver;
    else if (s.rover.quality == 0)
      s.stage = Stage::NoPosition;
    else
      s.stage = Stage::Acquiring;
    return s;
  }

  /// Report what changed since the last check.
  void changes(double now) {
    State s = state(now);
    auto report = [&](bool was, bool is, const char *source, const char *on,
                      const char *off) {
      if (was != is)
        note(is ? Severity::Info : Severity::Warning, source, is ? on : off);
    };
    report(previous.dab.alive, s.dab.alive, "dab", "data arriving",
           "no more data");
    report(previous.receiver.alive, s.receiver.alive, "receiver",
           "data arriving", "no more data");
    report(previous.rover.known, s.rover.known, "receiver",
           "position available", "no current position");
    report(previous.ssr.complete, s.ssr.complete, "ssr", "corrections complete",
           "corrections incomplete");
    report(previous.output.active, s.output.active, "output",
           "sending corrections", "stopped sending corrections");
    previous = s;
  }
};

Engine::Engine(const Config &config, Logger &logger, Output output)
    : impl_(std::make_unique<Impl>(config, logger, std::move(output))) {}
Engine::~Engine() = default;

void Engine::correctionInput(const uint8_t *data, size_t size, double now) {
  if (!size)
    return;
  impl_->dabSeen = now;
  impl_->dab.bytes += size;
  impl_->frames.feed(data, size);
  std::vector<uint8_t> payload;
  while (impl_->frames.next(payload))
    impl_->payload(payload, now);
}

void Engine::receiverConnected(double now) {
  impl_->receiverSeen.reset();
  impl_->setup.restart(now);
}

void Engine::receiverInput(const uint8_t *data, size_t size, double now) {
  if (!size)
    return;
  // a receiver that was silent may have restarted and lost its settings
  bool silence =
      impl_->receiverSeen && now - *impl_->receiverSeen > kSetupSilence;
  if (silence || !impl_->setup.started())
    impl_->setup.restart(now);
  impl_->receiverSeen = now;
  impl_->receiver.bytes += size;
  for (const std::string &line :
       impl_->lines.feed(reinterpret_cast<const char *>(data), size))
    if (auto fix = io::parseGga(line))
      impl_->gga(*fix, now);
  impl_->setup.input(data, size, now);
  if (impl_->monitor)
    for (const std::string &line : impl_->monitor->input(data, size, now))
      impl_->note(Severity::Info, "spartn", line);
}

void Engine::poll(double now) {
  while (!impl_->due.empty() && impl_->due.front().time <= now) {
    Impl::Due d = impl_->due.front();
    impl_->due.pop_front();
    if (now - d.time <= kLate)
      impl_->epoch(d, now);
  }
  impl_->setup.poll(now);
  // state changes are checked a few times a second at most
  if (!impl_->checked || now - *impl_->checked >= 0.5) {
    impl_->checked = now;
    impl_->changes(now);
  }
}

std::optional<double> Engine::nextDeadline() const {
  std::optional<double> next = impl_->setup.nextDeadline();
  if (!impl_->due.empty() && (!next || impl_->due.front().time < *next))
    next = impl_->due.front().time;
  return next;
}

State Engine::state(double now) const { return impl_->state(now); }

} // namespace zzssr
