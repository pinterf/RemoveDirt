# ---------------------------------------------------------------------------
#  CMake toolchain: Linux (x86_64, aarch64) via zig, e.g. cross-compiled on Windows
#
#  zig (https://ziglang.org, or "pip install ziglang") contains Clang, lld and the
#  headers of every glibc version. The plugin works from the given glibc on, a normal
#  build only from the one of the build machine on. libc++ is linked statically:
#  the plugin depends only on glibc.
#
#  Usage (see build_linux_zig.bat):
#    cmake -S . -B build/linux_x86_64 -G Ninja -DCMAKE_BUILD_TYPE=Release ^
#          -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/zig-linux.cmake ^
#          -DZIG=C:/zig/zig.exe -DRD_LINUX_ARCH=x86_64
# ---------------------------------------------------------------------------

if(NOT RD_LINUX_ARCH MATCHES "^(x86_64|aarch64)$")
  message(FATAL_ERROR "RD_LINUX_ARCH must be x86_64 or aarch64 (now '${RD_LINUX_ARCH}')")
endif()
# 2.27: the oldest one of the VapourSynth wheels (manylinux_2_27). scripts/make_wheels.py checks it
set(RD_GLIBC "2.27" CACHE STRING "The oldest glibc on which the plugin has to work")

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR ${RD_LINUX_ARCH})

file(TO_CMAKE_PATH "${ZIG}" ZIG)
if(NOT EXISTS "${ZIG}")
  message(FATAL_ERROR "zig not found: set ZIG to the full path of the program (now '${ZIG}')")
endif()

# the try_compile projects re-read this file without the cache of the outer project
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES ZIG RD_LINUX_ARCH RD_GLIBC)

set(CMAKE_CXX_COMPILER "${ZIG}" c++ -target ${RD_LINUX_ARCH}-linux-gnu.${RD_GLIBC})
# -s: no debug information of libc++.
# -z nodelete: needed. zig links no crtbeginS.o, which calls __cxa_finalize when a library is unloaded: the destructors of
# the static objects stay registered, and the process crashes at its exit if the host has unloaded the plugin before
# (VapourSynth does, seen with zig 0.17.1). So the library stays in memory, the destructors run at the exit.
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-s -Wl,-z,nodelete")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
