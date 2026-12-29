# RemoveDirt - pfmod

## Change log

- (20261229 v1.2)
  - Fixes, RestoreMotionBlocks. The output is different where one of these applies:
    - Width not a multiple of 8 (since 0.9.1): each row of blocks was shifted to the left by width % 8 pixels. A growing part at the right side
      was never restored, and the result could depend on unused bytes at the end of the lines: not repeatable, even with one thread
    - The incomplete blocks at the right and the bottom edge are processed, too, if the width or height is not a multiple of 8.
      The missing pixels are the repeated last ones. Until now this part was always the filtered picture
    - Crash if the frame was smaller than 2 * dist + 2 blocks (32 pixels with the default dist), or dist was too large (since 0.9.1)
    - Crash with show=true if grey=true or the clip is Y (since 1.0)
    - Crash with 4:4:0 and 4:1:0 clips (since 0.9.1). They give an error, like 4:1:1
    - The format, size and length of "alternative" was not checked (since 0.9.1)
    - 4:4:4: only the half of the V edges was checked in the C version (since 0.9.3), e.g. on ARM
  - Fixes, VapourSynth (since 1.0):
    - RestoreMotionBlocks: random output with more than one thread (issue #5)
    - RestoreMotionBlocks: memory leaks (issue #5)
    - RestoreMotionBlocks: "neighbour" without "neighbour2" was ignored, "restore" was used instead of it. The RemoveDirt script gives it like this
  - Fix, SCSelect: the last frame was always "scene begin", now it is "scene end" (since 0.9.1)
  - Fix: wrong debug output on Linux and macOS (since 0.9.3)
  - AviSynth: C interface instead of C++. Classic AviSynth 2.6 needs LoadCPlugin, LoadPlugin does not work there any more
  - AviSynth+: SCSelect is MT_NICE_FILTER, it was MT_SERIALIZED. VapourSynth: SCSelect can run in parallel
  - VapourSynth: only the needed frames are requested from "alternative" and from the scene clips of SCSelect
  - AVX2 and NEON support. SIMD also for 10-16 bit block differences and for 32 bit float SCSelect (about 4 times faster)
  - Python wheels for VapourSynth R74 and newer: Windows x64, macOS, Linux x86-64 and aarch64 (issue #4)
  - Builds for Windows ARM64, macOS (arm64 and x86-64), Linux (x86-64 and aarch64, glibc 2.27 or newer), and Windows XP and 7
  - Source: common core for AviSynth and VapourSynth, Visual Studio 2026 solution, new CMake files, tests
  - Update documentation

- (20250108 v1.1)
  - Fix SCSelect (VapourSynth)

- (20250108 v1.0)
  - Remove YUY2 support (not even with "planar hack")
  - VapourSynth support (API 4) (dual Avisynth/VapourSynth plugin)
    VS version supports the very same basic parameters like the Avisynth version except
    some historical compatibility parameters:
    - RestoreMotionBlocks is omitting "planar"
    - SCSelect is omitting "planar", "cache", "gcache"

- (20210223 v0.9.3)
  - Fix a crash, which can occur on non mod8 sources

- (20210108)
  - No functional change since v0.9.2
  - Linux/GCC port
  - CMake build system, automatic C-only version for non-intel 
  - TemporalRepair port which was moved to RgTools in 2019, deleted from here.

- (20190328-0405 v0.9.x WIP)
  - Add TemporalRepair from RepairT.DLL
  - Reports MT mode for Avisynth+: MT_NICE_FILTER
  - fix a small bug in mode 3 SSE2
  - x64 version, rewrite to SIMD intrinsics
  - create pure C functions 
  - Fix mode 1-3 which relied on having the same pitch for multiple different frames
  - support avs 2.6 8 bit color spaces
  - Move to LLVM 8.0: http://releases.llvm.org/download.html#8.0.0, pre-built libraries Windows (64-bit)
    Uninstall old LLVM anyway
    Install/Add LLVM for System Path

- (20190324 v0.9.2)
  - RestoreMotionBlocks: 10-16 bit support. Relevant threshold and noise parameters are bit depth independent.
  - minor speedup
  - SCSelect: add support for 10-16 bits and 32 bit float clips
  - SCSelect: add support for planar RGB
  - FIX: SCSelect: make it work properly for large frames (>8MPixel)
  - FIX: SCSelect: Makes use the whole frame: now counts the rightmost non-mod32 pixels as well.
  - Clang 7.0.1 support (LLVM) with Visual Studio 2017 (15.9.9) (LLVM 8.0.0: not tried yet)
    - Install LLVM 7.0.1 (http://releases.llvm.org/download.html, Windows pre-built libraries)
    - Install Clang Power Tools & LLVM Compiler Toolchain
      - https://marketplace.visualstudio.com/items?itemName=caphyon.ClangPowerTools
        https://www.clangpowertools.com/CHANGELOG.html 
      - https://marketplace.visualstudio.com/items?itemName=LLVMExtensions.llvm-toolchain
  - update html docs
  - add clang-built DLLs to the released version

- (20190314 v0.9.1)
  - project moved to github: https://github.com/pinterf/RemoveDirt
  - built using Visual Studio 2017
  - x64 build for Avisynth+
  - Added version resource to DLL
  - Changed to AVS 2.6 plugin interface
  - Fix: RestoreMotionBlocks: grey=false: it was copying 8x4 chroma pixels for YV12 and 8x8 for YUY2 instead of 4x4 and 8x4 blocks
  - Fix: SCSelect: Old v0.9 SSE2 code omitted difference checking for every second 8 columns
  - Removed MMX code, now requires SSE2
  - Reports MT Modes for Avisynth+: MT_SERIALIZED for SCSelect
  - Reports MT Modes for Avisynth+: MT_MULTI_INSTANCE for RestoreMotionBlocks (may not be any faster)
  - Added Y, YV16 and YV24 support besides existing YV12 and planar-hacked-YUY2
  - Note: This mod does not support other filters appearing in 1.0beta.

- (20190312)
  Initial source v0.9 (2005/05/07) moved to VS2017 project 