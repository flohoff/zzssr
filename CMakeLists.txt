cmake_minimum_required(VERSION 3.16)
project(zzssr C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall> $<$<COMPILE_LANGUAGE:CXX>:-Wextra>)

option(SANITIZE "build with address and undefined behaviour sanitizers" OFF)
if(SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all)
  add_link_options(-fsanitize=address,undefined)
endif()
option(COVERAGE "build for gcov" OFF)
if(COVERAGE)
  add_compile_options(--coverage -O0)
  add_link_options(--coverage)
endif()

add_library(
  ssrz
  src/ssrz/corrections.cpp
  src/ssrz/decoder.cpp
  src/ssrz/frame.cpp
  src/ssrz/metadata.cpp
  src/ssrz/signals.cpp)
target_include_directories(ssrz PUBLIC src)

# Parts of RTKLIB used for broadcast ephemerides, time and geometry. Built with
# its own settings; its warnings are not ours to fix.
add_library(
  rtklib STATIC
  third_party/rtklib/ephemeris.c
  third_party/rtklib/geoid.c
  third_party/rtklib/preceph.c
  third_party/rtklib/rtcm.c
  third_party/rtklib/rtcm2.c
  third_party/rtklib/rtcm3.c
  third_party/rtklib/rtcm3e.c
  third_party/rtklib/rtkcmn.c
  third_party/rtklib/sbas.c
  third_party/rtklib/sofa.c
  third_party/rtklib/tides.c
  third_party/rtklib/trace.c)
target_include_directories(rtklib SYSTEM PUBLIC third_party/rtklib)
target_compile_definitions(rtklib PUBLIC ENAGLO ENAGAL ENAQZS ENACMP ENAIRN
                                         NFREQ=3 NEXOBS=3)
target_compile_options(rtklib PRIVATE -w)
if(SANITIZE)
  # RTKLIB shifts into the sign bit in its bit field helpers; not our code
  target_compile_options(rtklib PRIVATE -fno-sanitize=shift)
endif()
target_link_libraries(rtklib PUBLIC m)

option(ZZSSR_SPARTN "SSRZ to SPARTN conversion for u-blox receivers" ON)

# Ephemerides and satellite corrections
add_library(
  osr
  src/eph/ephemeris_store.cpp
  src/osr/antenna.cpp
  src/osr/atmosphere.cpp
  src/osr/correction_store.cpp
  src/osr/grid_interpolation.cpp
  src/osr/ionosphere.cpp
  src/osr/satellite.cpp
  src/osr/site.cpp
  src/osr/troposphere.cpp
  third_party/iers/f2c_pow.c
  third_party/iers/gmf.c)
set_source_files_properties(third_party/iers/gmf.c PROPERTIES COMPILE_OPTIONS
                                                              -w)
target_link_libraries(osr PUBLIC ssrz PRIVATE rtklib)
target_include_directories(osr PUBLIC src)

# Virtual station observations and RTCM output
add_library(
  convert
  src/convert/converter.cpp
  src/convert/datum.cpp
  src/convert/observation.cpp
  src/io/nmea.cpp
  src/rtcm/encoder.cpp)
target_link_libraries(convert PUBLIC osr PRIVATE rtklib)

if(ZZSSR_SPARTN)
  # SPARTN output for receivers that take it (u-blox ZED-X20P)
  add_library(spartn src/spartn/crc.cpp src/spartn/debug.cpp
              src/spartn/frame.cpp src/spartn/generator.cpp
              src/spartn/messages.cpp)
  target_link_libraries(spartn PUBLIC convert osr)
endif()

# The library for applications: no files, sockets, threads or clocks.
add_library(zzssr src/lib/engine.cpp src/receiver/setup.cpp
            src/receiver/ubx_monitor.cpp)
target_link_libraries(zzssr PRIVATE convert rtklib)
target_include_directories(zzssr PUBLIC src)
if(ZZSSR_SPARTN)
  target_link_libraries(zzssr PRIVATE spartn)
  target_compile_definitions(zzssr PUBLIC ZZSSR_WITH_SPARTN)
endif()

# The Linux program around it.
# (the target needs a name of its own: "zzssr" is the library)
add_executable(zzssr_program src/app/console.cpp src/app/links.cpp
                             src/app/main.cpp src/app/recorder.cpp)
set_target_properties(zzssr_program PROPERTIES OUTPUT_NAME zzssr)
target_link_libraries(zzssr_program zzssr)

include(GNUInstallDirs)
set(DATUM_DIR ${CMAKE_INSTALL_FULL_DATADIR}/zz-ssr/contrib)
target_compile_definitions(
  zzssr_program PRIVATE ZZSSR_DATUM_FILE="${DATUM_DIR}/etrf_adv-itrf.dat")
# The antenna file is not part of the package; the Debian package can fetch it.
target_compile_definitions(
  zzssr_program
  PRIVATE ZZSSR_ANTEX_FILE="${CMAKE_INSTALL_FULL_LOCALSTATEDIR}/lib/zz-ssr/igs20.atx")
install(TARGETS zzssr_program DESTINATION ${CMAKE_INSTALL_BINDIR})
install(FILES contrib/etrf_adv-itrf.dat DESTINATION ${DATUM_DIR})

add_executable(obscompare tools/obscompare.cpp)
target_link_libraries(obscompare convert rtklib)

add_executable(ssicompare tools/ssicompare.cpp)
target_link_libraries(ssicompare osr)

add_executable(ssrzdump tools/ssrzdump.cpp)
target_link_libraries(ssrzdump ssrz)

# Tests; the C++ ones need Catch2 3 (Debian: libcatch2-dev).
enable_testing()
find_package(Catch2 3 QUIET)
if(Catch2_FOUND)
  add_executable(
    unit_tests
    tests/test_atmosphere.cpp
    tests/test_bits.cpp
    tests/test_convert.cpp
    tests/test_correction_store.cpp
    tests/test_corrections.cpp
    tests/test_engine.cpp
    src/app/console.cpp
    src/app/links.cpp
    src/app/recorder.cpp
    tests/test_ephemeris.cpp
    tests/test_frame.cpp
    tests/test_grid.cpp
    tests/test_metadata.cpp
    tests/test_receiver.cpp
    tests/test_robustness.cpp
    tests/test_satellite.cpp
    tests/test_site.cpp)
  if(ZZSSR_SPARTN)
    target_sources(unit_tests PRIVATE tests/test_spartn_frame.cpp
                                   tests/test_spartn_messages.cpp
                                   tests/test_spartn_generator.cpp)
    target_link_libraries(unit_tests spartn)
  endif()
  target_link_libraries(unit_tests zzssr convert rtklib
                                   Catch2::Catch2WithMain)
  include(Catch)
  catch_discover_tests(unit_tests)
else()
  message(WARNING "Catch2 3 not found: unit tests disabled")
endif()

# Comparison with a run of the reference converter (tools/refrun). SSI_REF is a
# directory holding stream.rtcm and ref.log; the data is not in the repo.
set(SSI_REF
    ""
    CACHE PATH "directory with a reference run")
if(EXISTS ${SSI_REF}/ref.log)
  add_test(NAME reference_log
           COMMAND ssicompare ${SSI_REF}/stream.rtcm ${SSI_REF}/ref.log)
endif()

# The program against a simulated receiver on a pseudo terminal.
find_program(PYTHON3 python3)
if(PYTHON3)
  add_test(NAME reconnect
           COMMAND ${PYTHON3} -I ${CMAKE_SOURCE_DIR}/tests/test_reconnect.py
                   $<TARGET_FILE:zzssr_program>)
  set_tests_properties(reconnect PROPERTIES TIMEOUT 120)
endif()

# The antenna file has a default place.
add_test(NAME default_antex COMMAND zzssr_program --help)
set_tests_properties(
  default_antex
  PROPERTIES PASS_REGULAR_EXPRESSION
             "usage: zzssr \\[options\\].*--antex FILE +satellite antennas \\[[^]]*/lib/zz-ssr/igs20\\.atx\\]")

find_program(PERL perl)
add_test(NAME tools COMMAND ${PERL} ${CMAKE_SOURCE_DIR}/tests/test_tools.pl
                            ${CMAKE_SOURCE_DIR}/tools)

# Comparison with the output of the SSRZ Python demonstrator, if available.
set(SSRZ_DEMO
    ""
    CACHE PATH "test_data directory of the SSRZ Python demonstrator")
find_program(PYTHON3 python3)
if(PYTHON3 AND EXISTS ${SSRZ_DEMO}/FRA1060i.ssz)
  add_test(
    NAME demo_reference
    COMMAND
      ${PYTHON3} -I ${CMAKE_SOURCE_DIR}/tests/compare_demo.py
      $<TARGET_FILE:ssrzdump> ${SSRZ_DEMO}/FRA1060i.ssz
      ${SSRZ_DEMO}/SSRZ_demo/FRA1060i_ssr.txt)
endif()
