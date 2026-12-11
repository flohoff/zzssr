# zzssr

Open SSRZ to RTCM observation converter: library and Linux program.
GPS, GLONASS, Galileo and BeiDou.

No vendor code, no disassembly: SSRZ spec and black-box comparison only.

## License

BSD-2-Clause, see `LICENSE`. `third_party/` has its own licenses.

## Build

    cmake -S . -B build && cmake --build build && ctest --test-dir build

Tests need `libcatch2-dev`. Options: `-DSANITIZE=ON`, `-DCOVERAGE=ON`.
The `demo_reference` test needs `-DSSRZ_DEMO=dir`: test_data of the SSRZ Python demo.

## Debian package

    gbp buildpackage -us -uc

Release, built and uploaded by [tag2upload](https://gl.zz.de/zz/tag2upload):

    gbp dch --release --commit
    gbp tag
    git push --follow-tags

## Antenna file

`--antex` needs the IGS satellite antenna file `igs20.atx` (about 60 MB, not in the repo):

    curl -O https://files.igs.org/pub/station/general/igs20.atx

- Earlier releases: `https://files.igs.org/pub/station/general/pcv_archive/`
- Update it regularly: satellites and their numbers change.

## Run

    build/zzssr --antex igs20.atx --datum contrib/etrf_adv-itrf.dat
    zzssr --antex igs20.atx      # installed: datum file from /usr/share/zz-ssr/contrib
    wradio -u /sapos/dab

`/sapos` must exist and be writable (or use `--dab`).
`--help` lists all options.

## Receiver setup

    build/zzssr ... --rate 10 --gnss gps,glonass,galileo,beidou

- Detected on connect: Unicore (UM980 family), Quectel LC29H, u-blox.
- `--rate`: GGA per second (1, 2, 5, 10, 20).
- `--gnss`: systems to track; the others are disabled.
  Corrections are sent only for these, even if the receiver refuses them.
- Without these options settings are left alone.
- Sent again after a reconnect or 3 s of silence.
- Unicore: never saved in the receiver.
- u-blox (protocol 27+, e.g. ZED-X20P): RAM layer only, never saved.
  `--gnss` and `--rate` via UBX-CFG-VALSET; SBAS is left alone.
  Always sets 7 decimals in NMEA positions (CFG-NMEA-HIGHPREC).

Quectel LC29H (BA, CA, DA, EA):

- Settings only apply after saving: **saved in the module**, which reboots.
- Written only if different, at most once per run.
- Rover mode is always ensured.
- At most 10 Hz.
- `--gnss` sets: gps,glonass,galileo,beidou,qzss; gps,galileo,beidou,qzss;
  gps,galileo,qzss; gps,beidou,qzss; gps,beidou; gps,qzss; beidou; gps.
- `$PQTMRESTOREPAR` restores the defaults (not sent by us).

Connection:

- Reconnects after unplugging, errors or 15 s without data.
- Use `/dev/serial/by-id/...`: `ttyUSB` numbers can change.
- `--no-setup`: send nothing but corrections. `--no-send`: send nothing.

The receiver must already send GGA, or `--rate` must be given.

## SPARTN

Experimental, **does not work yet**. Off by default:

    cmake -DZZSSR_SPARTN=ON ..
    build/zzssr ... --spartn

- SPARTN instead of RTCM for the u-blox ZED-X20P; other receivers still get
  RTCM. Needs receiver identification (not with `--no-setup` or `--no-send`).
- GPS, Galileo, BeiDou; unencrypted. GLONASS and QZSS are not sent.
- `--spartn-debug` enables UBX-RXM-COR, UBX-NAV-SIG, UBX-MON-COMMS and the
  UBX-INF messages on USB and logs every SPARTN frame sent and what the
  receiver makes of it: used or not, corrections applied per system, USB
  parse and skip counts, text messages, pseudorange residuals. Also the
  ephemeris issue numbers sent. `--spartn-debug-raw` adds every frame as hex.
- Test options (see `--help`): `--spartn-offset`, `--spartn-continuity`,
  `--spartn-siou`, `--spartn-area`, `--spartn-aiou`, `--spartn-spacing`,
  `--spartn-nodes`, `--spartn-constant`, `--spartn-atmosphere-interval`,
  `--spartn-atmosphere-lag`, `--spartn-zero`, `--spartn-no-atmosphere`,
  `--spartn-no-ionosphere`, `--spartn-no-troposphere`, `--spartn-gad-only`,
  `--spartn-no-gad`, `--spartn-empty-hpac`.
- The receiver is reset once per run (UBX-CFG-RST, hot start) before it is
  configured; no RTCM is sent to it while it is being identified.
- Orbit, clock, bias every epoch; area and atmosphere every 10 s.
- Atmosphere: plane per area (polynomial type 1), 5x5 nodes of 0.2 degrees
  around the rover. Residual grid is an option (`GeneratorOptions::grid`).
- Without the option there is no library `spartn`, and `--spartn` stops with
  "this build has no SPARTN support".

Status on a ZED-X20P (HPG 2.12): **orbit, clock and bias alone are applied**
(`--spartn-no-atmosphere --gnss gps`: SPARTN is the source of 8 signals, code
and carrier corrected, GGA quality 5). As soon as any area (GAD) or atmosphere
(HPAC) message is sent, nothing is applied and the fix stays autonomous (GGA
quality 1/2), although the receiver parses every message without errors and
`UBX-RXM-COR` marks all of them used.

Tried, no change (all with GAD and/or HPAC present):

- GPS only, Galileo only, all three systems.
- Time tags in the satellite system time (BDS = GPS - 14 s; this one was
  needed, otherwise GPS/GAL were marked not used), 32 and 16 bit tags, epoch
  not later than the GGA, area and atmosphere stamped 5 s earlier.
- IODE, IODnav and BDS IODC equal to the receiver's own broadcast numbers
  (from `UBX-RXM-SFRBX`).
- Zero corrections (values do not matter); biases in mask order.
- Polynomial type 0 and 1, with and without grid; 5x5 at 0.2, 8x8 at 3.2,
  2x2 at 1.0 degrees; troposphere only, ionosphere only, empty HPAC.
- GAD only, HPAC only, GAD and HPAC every epoch.
- SIOU 0 and 258, AIOU 0 and 1, area id 0 and 5, solution/processor id 1/0
  and 6/12, EOS on the last or on every OCB message.
- Continuity indicators credited as 320 s at start.
- SBAS on and off, receiver hot start before sending.
- Port settings: SPARTN input is on for USB (default); `CFG-SPARTN-USE_SOURCE`
  is IP (default); the receiver prints no INF text about it.

Checked and fine: the rover is inside the area, signs and units of orbit,
clock and biases follow the specification, no bytes are skipped on the USB
port, the receiver implements SPARTN 2.0.2 (the version used here).
UBX-MON-MSGP and UBX-RXM-SPARTN do not exist on this firmware.

Not tried: satellite yaw, non-zero URE in OCB, GLONASS; comparison with an
unencrypted real stream (none available), which would show whether the
receiver accepts any GAD/HPAC pair.

## Specifications

- SPARTN Interface Control Document v2.0.2 (2022-02-21): <https://www.spartnformat.org>
- u-blox ZED-X20P Integration Manual, UBXDOC-963802114-12901: <https://www.u-blox.com>
- u-blox 20 HPG 2.00 Interface Description, UBXDOC-304424225-19888: <https://www.u-blox.com>
- SSRZ specification v1.1.3 (2025-04-15): no public link known; service description:
  <https://gepos.sapos.de/wp-content/uploads/2025/02/202502_Produktinformation_PPP_RTK_v1_3.pdf>

## TCP server

    build/zzssr ... --serve 0.0.0.0:2000
    nc localhost 2000

- Receiver data as received, to up to 16 clients; their input is discarded.
- `--serve 2000`: local clients only.
- No authentication; the data contains your position.
- Clients more than 64 KiB behind are disconnected.

## Recording

    build/zzssr ... --record run.rec

- Both inputs as received, time stamped; never overwrites a file.
- About 10-25 MB per hour; contains your position.
- `tools/unrec dab run.rec >dab.rtcm`, `tools/unrec rover run.rec >rover.nmea`.

## Library

Target `zzssr`, headers in `src/lib`: `engine.hpp`, `state.hpp`, `logger.hpp`.
No files, sockets, threads or clocks inside.

- `correctionInput()`: RTCM bytes from DAB.
- `receiverInput()`: bytes from the receiver (GGA).
- `Output` callback: RTCM for the receiver.
- `receiverConnected()`: identify and configure the receiver again.
- `Config::receiver`: position rate and satellite systems.
- `state()`: stage, input health, SSR completeness, receiver type, satellites,
  position.
- `Logger`: all messages, by severity.

`src/app` is the Linux program around it.

## ESP32 measurements

Library only, 300 s of a recording replayed from flash, no Wi-Fi or Bluetooth.
ESP-IDF 6.1.1, `-O2`. Both chips compute `double` in software.

| | ESP32-C5HR8 | ESP32-P4 rev 3.2 |
|---|---|---|
| Measured | 2026-12-03 | 2026-12-03 |
| CPU | RISC-V, 1 core, 240 MHz, no FPU | RISC-V, 2 cores, 400 MHz, single precision FPU |
| PSRAM | 8 MB quad, 80 MHz | 32 MB hex, 200 MHz |
| Per epoch (1 Hz) | 0.87 s average, 0.95 s worst | 0.48 s average, 0.53 s worst |
| CPU, all work, one core | 77 % | 42 % |
| DAB input, per chunk | 8.9 ms average, 81 ms worst | 2.8 ms average, 26 ms worst |
| Start, trimmed antenna file | 0.54 s | 0.30 s |
| PSRAM used | 3.2 MB after 300 s | 3.2 MB after 300 s |
| Stack | 8.9 KB | 9.0 KB |
| Image | 1.1 MB without the embedded test data | 1.1 MB without the embedded test data |

`double` operations in us:

| | add | mul | div | sqrt | sin | atan2 | exp | pow |
|---|---|---|---|---|---|---|---|---|
| C5 | 0.40 | 0.33 | 1.1 | 3.6 | 10.4 | 13.9 | 10.7 | 38.7 |
| P4 | 0.24 | 0.20 | 0.75 | 2.2 | 6.2 | 8.6 | 6.4 | 23.3 |

- The P4 is 1.8 times faster per epoch at 1.67 times the clock; the engine uses
  one of its two cores.
- Output with the clock not set: C5 code and phase of all 15920 observations
  identical to the PC; P4 (after the fix of message 1230) the whole RTCM stream.
- Compiles unmodified; needs `CONFIG_COMPILER_CXX_EXCEPTIONS=y`.
- Needs `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=0`: every `shared_ptr` creates a
  FreeRTOS mutex in internal RAM; with the default setting that RAM ran out and
  the program crashed (C5).
- Antenna file reduced to 286 KB: satellites without end date, no azimuth rows.

## Possible optimizations

None of these is implemented. Shares are from a profile on the PC.

CPU:

- Grid point distances once per epoch instead of per satellite
  (`grid_interpolation.cpp`): `hypot` is 20 %, the interpolation 11 %.
- Fewer orbit evaluations: about 360 `eph2pos` and 990 `glorbit` calls per
  epoch.
- Hot data in internal RAM, faster PSRAM clock: untested.

Memory:

- Correction history 300 s -> 90 s: 0.9 MB less on the PC, output of one
  recording identical; less margin for reception gaps.
- Own small state instead of two RTKLIB `rtcm_t`: about 2 MB less on the PC.
- Antenna patterns in flash: 0.2-0.4 MB less RAM on the PC.
- Without the RTKLIB geoid table: 261 KB less flash; only needed outside
  `kGeoid`.
- `shared_ptr` without a mutex: less internal RAM.

## Tools

    tools/record -t 2400 s.rec dab=unix:/sapos/dab rover=serial:/dev/ttyUSB0
    wradio -u /sapos/dab            # after record is listening
    tools/unrec dab s.rec >dab.rtcm
    build/ssrzdump dab.rtcm         # decode statistics
    build/ssrzdump -v dab.rtcm      # all decoded values
    tools/replay s.rec
    tools/refrun s.rec outdir       # reference converter on a recording (qemu)

DAB carries SSRZ and ephemeris (1019, 1020, 1042, 1046).

## Reference comparison

The reference converter is the vendor's program, used as a black box.

    cmake -S . -B build -DSSI_REF=dir   # dir: stream.rtcm, ref.log
    build/ssicompare stream.rtcm ref.log

`ref.log` comes from `tools/refrun`, `stream.rtcm` from `tools/unrec dab`.

## Observations and RTCM

`src/eph`, `src/osr`, `src/convert`, `src/rtcm`.
Output: 1006, 1008, 1033, 1230, 1074, 1084, 1094, 1124.

    build/obscompare s.rec out.rtcm contrib/etrf_adv-itrf.dat igs20.atx -s 120

Against the 2025-03-27 version, after start-up: phase within 5 mm, code within 4 cm.
Against the 2026-06-03 version, from the first epoch: the same limits.

Differences from an outdated antenna file reach decimetres for some satellites.

`tools/refrun` needs `REF_BIN` (the program) and `DATA` (antenna and datum files).
The 2026 version also needs `REPLAY_OPTS=--no-wait` and the option `-nv=1`.

Reference behaviour, found by black box comparison:

- 1006 = first GGA moved 100 m north; observations are computed for that
  position transformed to ITRF20, including the solid tide.
- Log lines use the untransformed position.
- Satellite antenna: carrier phase only; offset relative to band 1 plus the
  variation of the signal's frequency.
- Satellites without values on the nearest grid are dropped.
- New corrections are used about 6 s into their interval.
- Global VTEC order: cosine terms by order then degree, then sine terms.
- Gridded values: nearest grid only, plane fit, weights 1/d^3.
- Wet delay uses Tetens saturation pressure, not the spec humidity table.
- Geoid: 10 degree grid.
- Troposphere mapping improvement is not applied.
- BeiDou corrections name ephemerides by toe / 720 s modulo 240.
- Wind-up: orbit fixed satellite attitude, textbook sign inverted.

Known differences: gridded ionosphere up to 0.4 mm on some low satellites.

## SSRZ decoder

`src/ssrz`: ZM001-ZM007, 009-013, 024, in the metadata variants SAPOS sends.
Missing: ZM008 (QIX), satellite dependent global ionosphere.
ZM001/003/005 stay pending if the ZM002 of their interval was lost.

Where real data differs from spec v1.1.3:

- All bit masks are sent lowest bit first.
- Code biases are ordered by GNSS, signal, satellite.
- Grid resolution exponent is PC(2,0), not PC(2,1,0).
- ZM024 type code is `11 111 1101`.
- Troposphere mapping parameter count is inferred as (h+1)(v+1).
