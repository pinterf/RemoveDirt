# RemoveDirt CMake build: MinGW (GCC, Clang, llvm-mingw), Linux, macOS.
# MSVC and ClangCL use the solution: RemoveDirt.slnx (Visual Studio 2026).
#
# Examples:
#   cmake -B build -S . -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake_minimum_required(VERSION 3.16...3.31)

project("RemoveDirt" LANGUAGES CXX)
include(GNUInstallDirs)

# Avoid uselessly linking to unused libraries
set(CMAKE_STANDARD_LIBRARIES "" CACHE STRING "" FORCE)
set(CMAKE_C_STANDARD_LIBRARIES "" CACHE STRING "" FORCE)
set(CMAKE_CXX_STANDARD_LIBRARIES "" CACHE STRING "" FORCE)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED TRUE)
set(CMAKE_CXX_EXTENSIONS FALSE)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Target processor: Intel SIMD or NEON SIMD is turned on automatically.
# CMAKE_GENERATOR_PLATFORM covers the Visual Studio generators (-A ARM64).
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" ARCHID)
if(CMAKE_GENERATOR_PLATFORM)
  string(TOLOWER "${CMAKE_GENERATOR_PLATFORM}" ARCHID)
endif()
# macOS: -DCMAKE_OSX_ARCHITECTURES=x86_64 on Apple silicon (or arm64 on an Intel Mac)
if(APPLE AND CMAKE_OSX_ARCHITECTURES)
  if(CMAKE_OSX_ARCHITECTURES MATCHES ";")
    message(FATAL_ERROR "One architecture per build, the SIMD code is chosen for the whole build. "
      "Build arm64 and x86_64 separately, then join them with lipo.")
  endif()
  string(TOLOWER "${CMAKE_OSX_ARCHITECTURES}" ARCHID)
endif()
message(STATUS "Target processor: ${ARCHID}")
set(INTEL_SIMD "OFF")
set(NEON_SIMD "OFF")
if(ARCHID MATCHES "^(x86|x64|i[3-6]86|amd64|x86_64|win32)$")
  set(INTEL_SIMD "ON")
elseif(ARCHID MATCHES "^(aarch64|arm64)$")
  set(NEON_SIMD "ON")
endif()

option(ENABLE_INTEL_SIMD "Enable SIMD intrinsics for Intel processors" "${INTEL_SIMD}")
option(ENABLE_NEON_SIMD "Enable SIMD intrinsics for AArch64 processors" "${NEON_SIMD}")
option(RD_BUILD_TESTS "Build the test programs (tests/core_test.cpp, tests/plugin_test.cpp)" OFF)
if(ENABLE_INTEL_SIMD AND ENABLE_NEON_SIMD)
  message(FATAL_ERROR "ENABLE_INTEL_SIMD and ENABLE_NEON_SIMD are mutually exclusive")
endif()

if(MSVC)
  message(FATAL_ERROR "Use RemoveDirt.slnx (Visual Studio 2026) for the MSVC and ClangCL builds.")
else()
  if(ENABLE_INTEL_SIMD AND CMAKE_SIZEOF_VOID_P EQUAL 4)
    # SSE2 base for 32 bit x86 (x86-64 has it anyway); higher ISA levels are per file or per function.
    # -mfpmath=sse: GCC uses the x87 unit without it, the 32 bit float sums of SCSelect would be different
    add_compile_options(-msse2 -mfpmath=sse)
  endif()
  if(WIN32)
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -Wl,--enable-stdcall-fixup")
  elseif(APPLE)
    # macOS uses Clang's linker, doesn't like --no-undefined
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -Wl,-undefined,error")
    # Needed, not only smaller: on arm64 lld writes an empty unwind entry for each object file without code (the kernels
    # of the other processors), at the address of the next function. An exception cannot pass that function.
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -Wl,-dead_strip")
  elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # make sure there are no undefined symbols
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -Wl,--no-undefined")
  endif()
endif()

if(ENABLE_INTEL_SIMD)
  add_compile_definitions(INTEL_INTRINSICS)
elseif(ENABLE_NEON_SIMD)
  add_compile_definitions(NEON_INTRINSICS)
endif()

add_subdirectory("RemoveDirt")

# uninstall target
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake_uninstall.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake"
    IMMEDIATE @ONLY)

add_custom_target(uninstall
    COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_BINARY_DIR}/cmake_uninstall.cmake)
