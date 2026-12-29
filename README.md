# RemoveDirt

Temporal cleaning of film clips for AviSynth+ (and classic AviSynth 2.6) and VapourSynth, without damaging the parts in motion. By Rainer
Wittmann (Kassandro), maintained by Ferenc Pintér (pinterf).

* `RestoreMotionBlocks`: finds the 8x8 blocks in motion of an aggressively cleaned clip and restores them from another one
* `SCSelect`: selects a frame from one of three clips at scene begins, scene ends and global motion

RemoveDirt itself is a script function with these filters and others, see [Scripts](#scripts).

* Formats: planar, 8-16 bit, see [Formats](#formats)
* Builds: Windows x86, x64 (also for Windows XP and 7) and ARM64 (`RemoveDirt.dll`), Linux x86-64 and aarch64 (`libremovedirt.so`),
  macOS arm64 and x86-64 (`libremovedirt.dylib`, macOS 11.0 and 10.15 or newer)
* Requirements: none, no Visual C++ Redistributable is needed
* License: GPL v2 or later

Source: https://github.com/pinterf/RemoveDirt
Avisynth wiki: http://avisynth.nl/index.php/RemoveDirt
Forum: https://forum.doom9.org/showthread.php?t=176199

This page is a short reference. How the filters work, with hints for the usage: [RemoveDirt.htm](RemoveDirt/documentation/RemoveDirt.htm).
Changes: [CHANGELOG.md](CHANGELOG.md).

Version 1.2 was made with heavy AI assistance (Claude Opus 5.6, Anthropic): bug hunt, rewrite of the core, SIMD and NEON code, builds,
tests and documentation. Directed and reviewed by pinterf.

Note: old v0.9 DLLs with other names (`RemoveDirtT.dll`, `RemoveDirtSSE2.dll`) should be deleted from the plugin folder.

## Contents

- [Formats](#formats)
- [AviSynth and VapourSynth](#avisynth-and-vapoursynth)
- [RestoreMotionBlocks](#restoremotionblocks)
- [SCSelect](#scselect)
- [Scripts](#scripts)
- [Building](#building)

## Formats

* `RestoreMotionBlocks`: Y, YUV and YUVA 4:2:0, 4:2:2, 4:4:4, 8-16 bit integer.
* `SCSelect`: any planar format, 8-16 bit integer and 32 bit float.
* Any size, it does not have to be a multiple of 8.
* YUY2 and packed RGB (RGB24, RGB32, ...) give an error. Convert them first, e.g. `ConvertToYV16()`.

## AviSynth and VapourSynth

The same file is a plugin for both.

**AviSynth**: a C interface plugin since version 1.2.

* AviSynth+: `LoadPlugin` or the plugin folder, as before. MT mode: `MT_NICE_FILTER`, no `SetFilterMTMode` is needed.
* Classic AviSynth 2.6: only `LoadCPlugin("RemoveDirt.dll")` works, `LoadPlugin` does not.

**VapourSynth**: R55 or newer (API 4), namespace `removedirt`. For VapourSynth R74 or newer there are Python wheels (Windows x64, macOS,
Linux x86-64 and aarch64 with glibc 2.27 or newer), the plugin is then loaded automatically. They are files of the
[GitHub release](https://github.com/pinterf/RemoveDirt/releases), not on PyPI: download the one for the system, then e.g.

```
pip install vapoursynth_removedirt-1.2-py3-none-win_amd64.whl
```

Or without a wheel:

```
core.std.LoadPlugin("RemoveDirt.dll")   # not needed if it is in the plugin folder
clip = core.removedirt.RestoreMotionBlocks(clensed, clip, alternative=alt)
```

The parameters, defaults and output are the same as in AviSynth, but there is no `planar`, `cache` and `gcache`.

## RestoreMotionBlocks

```
RestoreMotionBlocks(clip, clip restore, clip neighbour, clip neighbour2, clip alternative, bool planar, bool show, bool debug,
  int gmthreshold, int mthreshold, int noise, int noisy, int dist, int tolerance, int dmode, int pthreshold, int cthreshold, bool grey)
```

All clips must have the same format and size. The length of the output is the one of the shortest clip.

| Clip | Default | |
|---|---|---|
| (first) | | the filtered clip, with motion artifacts |
| `restore` | | the blocks in motion are copied from here |
| `neighbour` | `restore` | motion detection: its frames n-1 and n+1 are compared |
| `neighbour2` | | if it is given together with `neighbour`: frame n of these two clips is compared, e.g. of motion compensated ones. Without `neighbour` it is not used |
| `alternative` | `restore` | the whole frame is taken from here if there is too much motion (`gmthreshold`), and where frame n-1 or n+1 does not exist |

The steps, for each 8x8 block:

1. Motion detection in luma, between the two neighbour frames.
2. The blocks around it are counted (`dist`, `tolerance`, `dmode`): more blocks are marked, or lonely ones are dropped.
3. The marked blocks are restored. Where this makes a visible edge, the block on the other side is restored, too (`pthreshold`, `cthreshold`),
   until there are no more of them.

| Parameter | Default | |
|---|---|---|
| `gmthreshold` | 80 | "global motion threshold", for the whole frame, in percent: with more than this percentage of restored blocks the output is the frame of `alternative` |
| `mthreshold` | 160 | "motion threshold", for one 8x8 block: motion if the sum of the absolute differences (SAD) of the block is at least this |
| `noise` | 0 | over 0: this is subtracted from the difference of each pixel, smaller differences do not count |
| `noisy` | -1 | 0 or more, and `noise` is over 0: motion if at least this number of pixels (of 64) has a difference over `noise`. `mthreshold` is not used |
| `dist` | 1 | the window of step 2: (2\*dist + 1) x (2\*dist + 1) blocks. 0: no step 2 |
| `tolerance` | 12 | a block has motion around it if more than this percentage of the window is in motion |
| `dmode` | 0 | marked are the blocks 0: with motion or with motion around them; 1: with motion around them; 2: with both |
| `pthreshold` | 10 | how much larger the difference at the edge of a restored block can be than in `restore`, luma |
| `cthreshold` | `pthreshold` | the same for chroma, U and V together |
| `grey` | false | true: only luma is processed, chroma remains the one of the first clip. For black and white films. Y clips: always |
| `show` | false | colours the restored blocks: red for motion, green for motion around them, blue for step 3. Not for Y clips |
| `debug` | false | number of blocks to DebugView, on Linux and macOS to stderr |
| `planar` | | no function, kept for compatibility. Only in AviSynth |

The thresholds are for 8 bit, they are scaled automatically for 10-16 bit.

## SCSelect

```
SCSelect(clip, clip sbegin, clip send, clip gmotion, float dfactor, bool debug, bool planar, int cache, int gcache)
```

For the `alternative` clip of `RestoreMotionBlocks`. It compares the frames of the first clip: d(n) is the difference of frames n and n+1 (luma,
or R, G and B).

| Output | When |
|---|---|
| `send`, scene end | d(n) > `dfactor` \* d(n-1), and the last frame |
| `sbegin`, scene begin | d(n-1) > `dfactor` \* d(n), and the first frame |
| `gmotion`, global motion | otherwise |

* `dfactor` (default 4.0): higher values give fewer scene changes. It should be over 1.
* `debug`: the decisions to DebugView, on Linux and macOS to stderr.
* `planar`, `cache`, `gcache`: only in AviSynth. `cache` and `gcache` are hints for the cache of classic AviSynth 2.6, `planar` has no function.

## Scripts

They need [RgTools](https://github.com/pinterf/RgTools), the second one also [MVTools2](https://github.com/pinterf/mvtools).

The function RemoveDirt of the original documentation:

```
function RemoveDirt(clip input, bool "_grey", int "repmode")
{
  _grey = default(_grey, false)
  repmode = default(repmode, 16)
  clmode = 17
  clensed = Clense(input, grey=_grey)
  sbegin = ForwardClense(input, grey=_grey)
  send = BackwardClense(input, grey=_grey)
  alt = Repair(SCSelect(input, sbegin, send, clensed), input, mode=repmode, modeU = _grey ? -1 : repmode)
  restore = Repair(clensed, input, mode=repmode, modeU = _grey ? -1 : repmode)
  corrected = RestoreMotionBlocks(clensed, restore, neighbour=input, alternative=alt, gmthreshold=70, dist=1, dmode=2,
    \ noise=10, noisy=12, grey=_grey)
  return RemoveGrain(corrected, mode=clmode, modeU = _grey ? -1 : clmode)
}
```

With motion compensation, for 8 mm film. From the film restoration scripts of videoFred and John Meyer. `limit`: the strength, 20 to 60.

```
function RemoveDirtMC(clip input, int "limit", bool "_grey")
{
  _grey = default(_grey, false)
  limit = default(limit, 40)
  superfilt = MSuper(RemoveGrain(input, 2), hpad=32, vpad=32, pel=2)
  super = MSuper(input, hpad=32, vpad=32, pel=2)
  bvec = MAnalyse(superfilt, isb=true, blksize=16, overlap=2, delta=1, truemotion=true)
  fvec = MAnalyse(superfilt, isb=false, blksize=16, overlap=2, delta=1, truemotion=true)
  bvec = MRecalculate(super, bvec, blksize=8, overlap=0, thSAD=100)
  fvec = MRecalculate(super, fvec, blksize=8, overlap=0, thSAD=100)
  Interleave(MFlow(input, super, bvec), input, MFlow(input, super, fvec))
  RestoreMotionBlocks(Clense(grey=_grey), last, alternative=RemoveGrain(2), pthreshold=6, cthreshold=8, gmthreshold=40, dist=3,
    \ dmode=2, noise=limit, noisy=4, grey=_grey)
  return SelectEvery(3, 1)
}
```

The same for VapourSynth is in [RemoveDirt.htm](RemoveDirt/documentation/RemoveDirt.htm).

## Building

### Visual Studio 2026

Open `RemoveDirt.slnx`. Configurations, for Win32 and x64:

* `Release`: MSVC, v145 toolset
* `Rel_Clang`: LLVM (ClangCL), the component "C++ Clang tools for Windows" is needed. This is the released `ClangCL` build.

Output: `Build\<platform>\<configuration>\RemoveDirt.dll`

### Visual Studio 2022

For Windows XP and Windows 7: open `RemoveDirt.sln`, configuration `Release_v141_xp`, for Win32 and x64. It needs the component "C++ Windows
XP Support for VS 2017 (v141) tools". This is the released `MSVC_XP` build.

The v143 toolset, in a developer command prompt (or `-p:Platform=Win32`):

```
msbuild RemoveDirt\RemoveDirt.vcxproj -p:Configuration=Release -p:Platform=x64 -p:PlatformToolset=v143 -p:SolutionDir=%CD%\
```

### Windows GCC or Clang

MinGW installed by MSYS2 (e.g. `C:\msys64\mingw64\bin` on the PATH), CMake and Ninja. From the project root:

```
cmake -B build\mingw -S . -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build\mingw
```

For Clang add `-DCMAKE_CXX_COMPILER=clang++`. Output: `build\mingw\RemoveDirt\RemoveDirt.dll`

### Windows on ARM64

Cross-compiled on x64 with [llvm-mingw](https://github.com/mstorsjo/llvm-mingw/releases) (UCRT), CMake and Ninja:

```
set LLVM_MINGW_ROOT=<llvm-mingw folder>
build_arm64_mingw.bat
```

Output: `out\ARM64\llvm-mingw\RemoveDirt.dll`

### Linux, macOS

```
git clone https://github.com/pinterf/RemoveDirt
cd RemoveDirt
cmake -B build -S .
cmake --build build
```

Output: `build/RemoveDirt/libremovedirt.so` (macOS: `.dylib`). Install (to `<libdir>/avisynth`) and uninstall:

```
sudo cmake --install build
sudo cmake --build build --target uninstall
```

* Build after clean: `cmake --build build --clean-first`
* `ENABLE_INTEL_SIMD` (x86) and `ENABLE_NEON_SIMD` (ARM64) are set automatically from the target processor. With `-DENABLE_INTEL_SIMD=OFF` or
  `-DENABLE_NEON_SIMD=OFF` a plain C build is made.
* macOS: one architecture per build. `-DCMAKE_OSX_ARCHITECTURES=x86_64` on Apple silicon makes the Intel version, `lipo` can join the two.

### macOS and Linux, cross-compiled on Windows

* `build_macos.bat`: arm64 and x86_64 in one file, with the clang of llvm-mingw, lld as `ld64.lld` and Apple's `MacOSX.sdk`. The setup is the one
  of the AviSynth+ macOS build (AviSynth+ documentation: contributing/cross_macos.rst). Output: `out\macOS\universal\libremovedirt.dylib`
* `build_linux_zig.bat`: x86-64 and aarch64 with [zig](https://ziglang.org) (`pip install ziglang`, or set `ZIG`). They work from glibc 2.27 on and do
  not need libstdc++. Output: `out\Linux\x86_64\libremovedirt.so`, `out\Linux\aarch64\libremovedirt.so`

### Release

`build_release.bat`: the ClangCL, v141_xp, ARM64, macOS and Linux builds and the documentation into `build\release\<version>\` and a .7z archive, and
the Python wheels into `build\release\wheels-<version>\`. A missing tool only skips its builds, with a warning; the switches are described at the top
of the file. `python scripts/make_wheels.py <release folder> [output folder]` makes only the wheels.

### Tests

```
cmake -B build -S . -DRD_BUILD_TESTS=ON
cmake --build build
build/RemoveDirt/rd_core_test
build/RemoveDirt/rd_plugin_test <full path of the plugin> [rounds]
```

* `core_test`: the processing against a simple reference, SIMD against C. The hash must be the same on every platform.
* `plugin_test`: the plugin in AviSynth and VapourSynth (one of them is enough), with many threads, too. On Windows `avisynth.dll` and
  `libvapoursynth.dll` (older versions: `vapoursynth.dll`) have to be found on the PATH.
* `tests/wheel_test.py`: an installed Python wheel.
