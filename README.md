# zzssr

Open SSRZ to RTCM observation converter: library and Linux program.
GPS, GLONASS, Galileo and BeiDou.

No vendor code, no disassembly: SSRZ spec and black-box comparison only.

## Purpose

A GNSS receiver alone is metres off. Satellite orbits and clocks, signal
delays, the ionosphere and the troposphere add up to errors that a
centimetre position must remove. The SAPOS SSRZ stream carries the
corrections in the DAB multiplex, so the rover needs no mobile data link.

![Errors corrected by the SSRZ stream](doc/ssrz-corrections.svg)

### Error sources

Corrected by the SSRZ stream:

- Satellite orbit: the broadcast ephemeris is off by about a metre. SSRZ
  sends radial, along-track and cross-track corrections to it (ZM002, every
  30 s).
- Satellite clock: the broadcast clock is off by about a metre. SSRZ sends an
  offset and a drift (ZM002, every 30 s) and a fast clock update (ZM001,
  every 5 s).
- Code biases: each signal has its own hardware delay in the satellite. They
  matter when signals are combined (ZM002, every 30 s).
- Phase biases: the same for the carrier phase. They keep the ambiguities
  integer, so the rover can fix them (ZM002, every 30 s).
- Ionosphere: charged particles delay the code and advance the phase, by
  metres up to tens of metres. The effect depends on frequency, satellite
  direction and time. SSRZ sends a global model, regional values per
  satellite and a residual on a grid (ZM006, ZM005, ZM003, every 30 s).
- Troposphere: the neutral atmosphere delays all signals by 2 to 25 m,
  depending on elevation. SSRZ sends scale factors to a model and residuals
  on a grid (ZM004, ZM007, every 30 s).

Computed by zzssr, not in the stream:

- Satellite antenna: the phase centre differs from the centre of mass and
  varies with direction and frequency (ANTEX file).
- Phase wind-up: the carrier phase depends on the orientation of both
  antennas.
- Solid earth tide: the ground moves by decimetres with moon and sun.
- Earth rotation (Sagnac): the Earth turns while the signal travels.
- Datum: the orbits are in ITRF, the receiver works in ETRF.

### PPP-RTK

- PPP: precise orbits and clocks from a service, no base station. The
  carrier phase ambiguities stay unknown, so convergence takes long.
- RTK: observations of a nearby base station cancel the common errors, and
  the ambiguities are fixed in seconds. It needs a base close to the rover.
- PPP-RTK: a network computes every error source separately, including phase
  biases and the atmosphere on a grid. The rover fixes the ambiguities with
  one receiver and no base station. SSRZ is such a state space format.

### Why SSRZ to observations

SSRZ gives the errors per source and place. Most receivers expect
observations of a base station (RTCM) and do not understand SSRZ.
zzssr evaluates the errors at the rover position and sends synthetic
observations of a virtual reference station next to it. The receiver's RTK
engine then works as with a real base: it differences rover and station
observations, the common errors cancel and the ambiguities get fixed.

## License

BSD-2-Clause, see `LICENSE`. `third_party/` has its own licenses.

## Antenna file

zzssr needs the IGS satellite antenna file `igs20.atx` (about 60 MB, not in the repo).
Without `--antex` it reads `/var/lib/zz-ssr/igs20.atx` (a different prefix
changes the path, see `--help`):

    sudo mkdir -p /var/lib/zz-ssr
    sudo curl -o /var/lib/zz-ssr/igs20.atx https://files.igs.org/pub/station/general/igs20.atx

The Debian package asks at installation whether to download it.

- Earlier releases: `https://files.igs.org/pub/station/general/pcv_archive/`
- Update it regularly: satellites and their numbers change.

## DAB reception

The SSRZ stream is a data service in the DAB multiplex (channel 5C).
zzssr reads RTCM frames (`--dab`):

- `unix:PATH`: listens on a unix socket, default `unix:/run/user/UID/sapos-dab`, in a
  systemd service with `RuntimeDirectory=` `unix:$RUNTIME_DIRECTORY/sapos-dab`.
- Anything else: serial device (`--dab-baud`). Text and NMEA lines between
  the frames are skipped.

Sources:

- [wradio-c100](https://github.com/flohoff/wradio-c100): Linux software for
  the wRadio C100 USB DAB receiver. `wradio-sapos -u <socket>` sends the
  frames to a listening unix socket, `--ntrip` to an NTRIP caster.
- [zz-si468x-dab-usb](https://github.com/flohoff/zz-si468x-dab-usb): an
  experimental DAB data receiver board with an Si468x. It appears as a USB
  serial device and passes the frames through: `--dab /dev/ttyACM0`
  (untested).

## Run

    build/zzssr --antex igs20.atx --datum contrib/etrf_adv-itrf.dat
    zzssr --antex igs20.atx      # installed: datum file from /usr/share/zz-ssr/contrib
    zzssr                        # antenna file from /var/lib/zz-ssr/igs20.atx
    wradio -u /run/user/$(id -u)/sapos-dab

`/run/user/UID` only exists during a login session (else use `--dab unix:PATH`).

The Debian package has a system service, user `sapos-dab`, not enabled:

    sudo editor /etc/default/zz-ssr    # receiver, DAB input
    sudo systemctl enable --now zz-ssr
    journalctl -u zz-ssr -f

- Socket: `/run/sapos-dab/sapos-dab`, for the user and group `sapos-dab`.
- A wradio unit: `User=sapos-dab`, `RuntimeDirectory=sapos-dab`,
  `RuntimeDirectoryPreserve=yes`.
- Restarted 5 s after any exit, without limit.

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

Experimental. On by default; turn it off with:

    cmake -DZZSSR_SPARTN=OFF ..
    build/zzssr ... --spartn

- SPARTN instead of RTCM for the u-blox ZED-X20P; other receivers still get
  RTCM. Needs receiver identification (not with `--no-setup` or `--no-send`).
- GPS, GLONASS, Galileo, BeiDou; unencrypted. QZSS is not sent. Time tags are in
  each system's own time (BDS = GPS - 14 s, GLONASS = UTC + 3 h).
- `--spartn-debug` enables UBX-RXM-COR, UBX-NAV-SIG, UBX-MON-COMMS and the
  UBX-INF messages on USB and logs every SPARTN frame sent and what the
  receiver makes of it: used or not, corrections applied per system, USB
  parse and skip counts, text messages, pseudorange residuals. Also the
  ephemeris issue numbers sent. `--spartn-debug-raw` adds every frame as hex.
- The receiver is reset once per run (UBX-CFG-RST, hot start) before it is
  configured; no RTCM is sent to it while it is being identified.
- Orbit, clock, bias every epoch; area and atmosphere every 10 s.
- Atmosphere: plane per area (polynomial type 1), 5x5 nodes of 0.2 degrees
  around the rover. Residual grid is an option (`GeneratorOptions::grid`).
- With `-DZZSSR_SPARTN=OFF` there is no library `spartn`, and `--spartn` stops with
  "this build has no SPARTN support".

Status on a ZED-X20P (HPG 2.12): **corrections are applied** (GGA quality 5,
RTK float, SPARTN is the source of the signals). The
receiver ignores all corrections when the user range error (SF024) of the
satellites is 0 ("unknown") and area or atmosphere messages are present;
orbit, clock and bias alone work with 0. The generator sends 2 (0.02 m), as
real SSRZ-derived SPARTN data does; 1 to 3 work, 4 was unstable in one run.

Not sent: satellite yaw, QZSS.

## Specifications

- SPARTN Interface Control Document v2.0.3 (2025-11):
  <https://www.spartnformat.org/wp-content/uploads/251107_SPARTN_v2.0.3.pdf>
- u-blox ZED-X20P Integration Manual, UBXDOC-963802114-12901: <https://www.u-blox.com>
- u-blox 20 HPG 2.00 Interface Description, UBXDOC-304424225-19888: <https://www.u-blox.com>
- SSRZ specification v1.1.4 (2026-03-11):
  <https://www.geopp.de/wp-content/uploads/2026/12/gpp_ssrz_v1_1_4_release_w20260311.pdf>
- SSRZ service description:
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

    tools/record -t 2400 s.rec dab=unix:/run/user/$(id -u)/sapos-dab rover=serial:/dev/ttyUSB0
    wradio -u /run/user/$(id -u)/sapos-dab  # after record is listening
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
  v1.1.4 caps the table value at a saturation pressure instead; not compared.
- Geoid: 10 degree grid.
- Troposphere mapping improvement is not applied.
- BeiDou corrections name ephemerides by toe / 720 s modulo 240.
- Wind-up: orbit fixed satellite attitude, textbook sign inverted.

Known differences: gridded ionosphere up to 0.4 mm on some low satellites.

## SSRZ decoder

`src/ssrz`: ZM001-ZM007, 009-013, 024, in the metadata variants SAPOS sends.
Missing: ZM008 (QIX), satellite dependent global ionosphere.
ZM001/003/005 stay pending if the ZM002 of their interval was lost.

Where real data differs from spec v1.1.4 (the grid resolution exponent PC(2,0)
was fixed there, v1.1.3 had PC(2,1,0)):

- All bit masks are sent lowest bit first.
- Code biases are ordered by GNSS, signal, satellite.
- ZM024 type code is `11 111 1101`.
- Troposphere mapping parameter count is inferred as (h+1)(v+1).

## Build

    cmake -S . -B build && cmake --build build && ctest --test-dir build

Tests need `libcatch2-dev`. Options: `-DSANITIZE=ON`, `-DCOVERAGE=ON`.
The `demo_reference` test needs `-DSSRZ_DEMO=dir`: test_data of the SSRZ Python demo.

## Debian package

Packages for amd64 and arm64 are in the repository <https://deb.zz.de>
(Debian trixie, component `zz`).

Download the signing key:

    sudo install -d -m 0755 /etc/apt/keyrings
    sudo curl -o /etc/apt/keyrings/zzrepo.asc https://deb.zz.de/zzrepo.asc

Create `/etc/apt/sources.list.d/zz.sources`:

    Types: deb
    URIs: https://deb.zz.de/debian
    Suites: trixie
    Components: zz
    Architectures: amd64 arm64
    Signed-By: /etc/apt/keyrings/zzrepo.asc

Then:

    sudo apt update && sudo apt install zz-ssr

The installation asks whether to download the antenna file (see above).
To fetch a new one, remove `/var/lib/zz-ssr/igs20.atx` and run
`sudo dpkg-reconfigure zz-ssr`.

Build:

    gbp buildpackage -us -uc

Release, built and uploaded by [tag2upload](https://gl.zz.de/zz/tag2upload):

    gbp dch --release --commit
    gbp tag
    git push --follow-tags
