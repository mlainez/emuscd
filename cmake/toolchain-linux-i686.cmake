# Cross-compile a 32-bit x86 Linux build with multilib, from an x86_64 host.
#
#   cmake -B build-linux-x86 -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-linux-i686.cmake \
#         -DCMAKE_BUILD_TYPE=Release
#
# There is no separate "i686-linux-gnu" cross-compiler package: Debian/Ubuntu
# treat 32-bit x86 as a multilib target of the native amd64 toolchain
# (gcc-multilib/g++-multilib), selected with -m32 on the same gcc/g++.
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR i686)

set(CMAKE_C_COMPILER gcc)
set(CMAKE_CXX_COMPILER g++)

# The same ISA floor and float handling as the 32-bit Windows build
# (toolchain-mingw-w32.cmake says why each flag is there): Pentium III /
# Athlon XP, floats on SSE, doubles on the x87 rounded to 53 bits by its
# precision control. Each double operation then rounds as an SSE2 one does,
# and the build renders the same bytes as an x86-64 build; rounded instead by
# a store and reload (-DEMUSC_X87_DOUBLE_PRECISION=OFF) it is slower and
# differs from it by one 16-bit step in rare samples.
set(EMUSC_I686_FLAGS "-m32 -march=pentium3 -mtune=generic -mfpmath=sse -O3 -pipe -fno-math-errno -fno-trapping-math -fno-signaling-nans")
set(CMAKE_C_FLAGS_INIT "${EMUSC_I686_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT "${EMUSC_I686_FLAGS}")
set(EMUSC_X87_DOUBLE_PRECISION ON CACHE BOOL
  "Round x87 arithmetic to double by precision control (32-bit x86, GCC)")

# Debian/Ubuntu keep the i386 ALSA library under the multiarch triplet
# directory (/usr/lib/i386-linux-gnu, from libasound2-dev:i386 after `dpkg
# --add-architecture i386`); CMAKE_LIBRARY_ARCHITECTURE is what makes
# find_library() look there instead of the native amd64 lib dir.
set(CMAKE_LIBRARY_ARCHITECTURE i386-linux-gnu)
