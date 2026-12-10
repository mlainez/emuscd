cmake_minimum_required(VERSION 3.12...3.30)

project(
  emuscd
  VERSION 0.7.0
  LANGUAGES C CXX)

include(CTest)

# Every binary this project produces should run without a compiler-specific
# runtime installed on the target machine: static-link the GCC/MinGW C++
# runtime everywhere, and on Windows also fold in libwinpthread so an .exe
# built here carries no MinGW DLLs at all (just the Windows system DLLs
# already present on any target, back to Windows 9x for the plain Win32 API
# calls this project uses).
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -static-libgcc -static-libstdc++")
  if(WIN32)
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -static")
  endif()
endif()

# No multiply-add contraction anywhere. A compiler that fuses a multiply and
# an add into one rounding decides which to fuse from the code around them,
# so two forms of one computation - a block path and its per-sample twin, or
# this tree and the last - would round differently on any target with a fused
# multiply-add (ARM64, x86-64-v3, a -march=native build) and only there. With
# contraction off, every target computes what the source says, and they all
# render the same bytes.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-ffp-contract=off)
endif()

# Link-time optimization for Release builds, on every target defined below:
# the libraries, and the tools and tests that compile engine sources directly.
# Rendered output is byte-identical with and without it on the native GCC and
# MinGW 32-bit toolchains. A toolchain with EMUSC_BASELINE_CHECK set is left
# out: that check disassembles the library's objects, which under LTO hold
# only compiler IR and would pass without checking anything.
option(EMUSC_LTO "Enable link-time optimization for Release builds" ON)
get_property(EMUSC_MULTI_CONFIG GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT EMUSC_LTO)
  message(STATUS "Link-time optimization: disabled (EMUSC_LTO=OFF)")
elseif(EMUSC_BASELINE_CHECK)
  message(STATUS "Link-time optimization: disabled (toolchain sets EMUSC_BASELINE_CHECK)")
elseif(EMUSC_MULTI_CONFIG OR CMAKE_BUILD_TYPE STREQUAL "Release")
  include(CheckIPOSupported)
  check_ipo_supported(RESULT EMUSC_IPO_SUPPORTED OUTPUT EMUSC_IPO_OUTPUT)
  if(EMUSC_IPO_SUPPORTED)
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)
    message(STATUS "Link-time optimization: enabled for Release")
  else()
    message(STATUS "Link-time optimization: not supported by this toolchain")
  endif()
endif()

# Profile-guided optimization, in three steps on one build directory, because
# a profile is matched to the object files by their path:
#   cmake -B build -DCMAKE_BUILD_TYPE=Release -DEMUSC_PGO=generate
#   cmake --build build && cmake/pgo-train.sh build <rom-dir> sc88=song.mid ...
#   cmake -B build -DEMUSC_PGO=use && cmake --build build
# It needs ROMs and MIDI files to train on, so no packaged build uses it.
# Rendered output is byte-identical with and without it on the native GCC and
# MinGW 32-bit toolchains; what it buys depends on the device and on how
# close the training songs are to what is played.
set(EMUSC_PGO "off" CACHE STRING
  "Profile-guided optimization: off, generate (instrument) or use (a profile)")
set_property(CACHE EMUSC_PGO PROPERTY STRINGS off generate use)
set(EMUSC_PGO_DIR "${CMAKE_BINARY_DIR}/pgo" CACHE PATH
  "Where EMUSC_PGO=generate writes its profile and EMUSC_PGO=use reads it")
if(NOT EMUSC_PGO STREQUAL "off")
  if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    message(FATAL_ERROR "EMUSC_PGO is implemented for GCC only")
  endif()
  if(EMUSC_PGO STREQUAL "generate")
    # Counters are updated without locking: train on one thread.
    add_compile_options(-fprofile-generate -fprofile-update=single
      "-fprofile-dir=${EMUSC_PGO_DIR}")
    foreach(kind EXE SHARED)
      set(CMAKE_${kind}_LINKER_FLAGS
        "${CMAKE_${kind}_LINKER_FLAGS} -fprofile-generate")
    endforeach()
  elseif(EMUSC_PGO STREQUAL "use")
    # A file the training never ran has no profile and is compiled as usual.
    add_compile_options(-fprofile-use "-fprofile-dir=${EMUSC_PGO_DIR}"
      -fprofile-correction -Wno-missing-profile)
  else()
    message(FATAL_ERROR "EMUSC_PGO must be off, generate or use")
  endif()
  message(STATUS "Profile-guided optimization: ${EMUSC_PGO} (${EMUSC_PGO_DIR})")
endif()

# A build whose doubles are computed on the x87 (32-bit x86 without SSE2) is
# slow because GCC stores and reloads every intermediate to round it to double
# (-fexcess-precision=standard, its default for ISO C++). This option drops
# those reloads and has the x87 round to double itself instead: it compiles
# with -fexcess-precision=fast and sets the x87 precision control to 53 bits
# at the start of every executable (libemusc/tools/x87_precision.h, which
# says what a thread that renders must do), widened again only inside the C
# library's transcendental functions. These belong together - the flag alone
# changes rendered output - so one option switches them all.
#
# On by default with the two 32-bit x86 toolchains (-march=pentium3
# -mfpmath=sse), which set it; off everywhere else. It is not byte-exact
# against a build without it: with the MinGW toolchain the SC-55,
# SC-55mkII, JV-880 and SC-88 render the same bytes with it as without, and
# the JV-1080 differs by one 16-bit step on two of its three demo songs, in
# 158 of 9.2 million samples and 51 of 10.8 million. Rendering takes 19% to
# 55% less CPU time with it there, depending on the device.
# -DEMUSC_X87_DOUBLE_PRECISION=OFF builds either toolchain without it.
option(EMUSC_X87_DOUBLE_PRECISION
  "Round x87 arithmetic to double by precision control (32-bit x86, GCC)" OFF)
if(EMUSC_X87_DOUBLE_PRECISION)
  add_compile_options(-fexcess-precision=fast)
  add_compile_definitions(EMUSC_X87_DOUBLE_PRECISION)
  add_library(emusc_x87_startup OBJECT
    libemusc/tools/x87_precision_startup.cc
    libemusc/tools/x87_precision_libm.cc)
  link_libraries(emusc_x87_startup)
  # The C library's transcendentals need the x87's full precision for the
  # length of a call: libemusc/tools/x87_precision_libm.cc wraps these.
  set(EMUSC_X87_WRAPPED sin cos tan asin acos atan sinh cosh tanh exp exp2
    expm1 log log2 log10 log1p cbrt pow atan2 hypot)
  foreach(function ${EMUSC_X87_WRAPPED})
    foreach(kind EXE SHARED)
      set(CMAKE_${kind}_LINKER_FLAGS
        "${CMAKE_${kind}_LINKER_FLAGS} -Wl,--wrap=${function},--wrap=${function}f")
    endforeach()
  endforeach()
  message(STATUS "x87 precision control: 53 bits, -fexcess-precision=fast")
endif()

add_subdirectory(libemusc)

# emuscd/ holds the realtime MIDI daemon for both platforms it's built on:
# emuscd itself (ALSA, Linux) or emusc-winmidi (WinMM, Windows). Neither is
# built on Apple platforms - no backend exists for it yet.
if(NOT APPLE)
  add_subdirectory(emuscd)
endif()
