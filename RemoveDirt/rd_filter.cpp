// RemoveDirt filters: parameters, checks and what happens for a frame, no AviSynth or VapourSynth dependency.
//
// By Rainer Wittmann <gorw@gmx.de>
// Additional work by Ferenc Pintér
//
// This program is free software; you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation; either version 2 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// To get a copy of the GNU General Public License write to the Free Software
// Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA, or visit
// http://www.gnu.org/copyleft/gpl.html .

#include "rd_filter.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX // MinGW has it already
#endif
#include <windows.h>
#endif

#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <stdexcept>

namespace removedirt {

bool ClipInfo::same_format(const ClipInfo& other) const {
  return width == other.width && height == other.height && plane_count == other.plane_count && bits == other.bits &&
    is_float == other.is_float && is_planar == other.is_planar && is_rgb == other.is_rgb &&
    subsampling_w == other.subsampling_w && subsampling_h == other.subsampling_h;
}

std::optional<double> Arguments::find(const char* name) const {
  for (const auto& value : values)
    if (value.first == name)
      return value.second;
  return std::nullopt;
}

int Arguments::get_int(const char* name, int default_value) const { return static_cast<int>(find(name).value_or(default_value)); }

bool Arguments::get_bool(const char* name, bool default_value) const { return find(name).value_or(default_value) != 0; }

namespace {

[[noreturn]] void error(const std::string& filter, const std::string& text) { throw std::runtime_error(filter + ": " + text); }

// DebugView shows it on Windows
#if defined(__GNUC__)
__attribute__((format(printf, 1, 2)))
#endif
void debug_printf(const char* format, ...) {
  char buffer[200];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
#ifdef _WIN32
  OutputDebugStringA(buffer);
#else
  fputs(buffer, stderr);
#endif
}

// The clips must have the format of the first one. Returns the length of the shortest one
int check_clips(const FilterDefinition& definition, const Arguments& args) {
  const ClipInfo& first = *args.clips[0];
  int frames = first.num_frames;
  size_t index = 0;
  for (const Parameter& parameter : definition.parameters) {
    if (parameter.type != 'c')
      continue;
    const std::optional<ClipInfo>& clip = args.clips[index++];
    if (!clip)
      continue;
    if (!clip->same_format(first))
      error(definition.name, std::string("the format or the size of the clip '") + parameter.name + "' is different");
    frames = std::min(frames, clip->num_frames);
  }
  return frames;
}

const FilterDefinition& definition_of(const char* name) {
  for (const FilterDefinition& definition : filter_definitions())
    if (std::string(definition.name) == name)
      return definition;
  throw std::logic_error(name);
}

// ------------------------------------------------------------
// RestoreMotionBlocks
// ------------------------------------------------------------

class RestoreMotionBlocks final : public Filter {
  enum Clip { CLIP, RESTORE, NEIGHBOUR, NEIGHBOUR2, ALTERNATIVE };
  enum Request { REQUEST_CLIP, REQUEST_RESTORE, REQUEST_BEFORE, REQUEST_AFTER };

  Clip before, after;            // the clips for the motion detection
  int before_offset, after_offset;
  Clip alternative;
  bool show;
  bool debug;
  int limit; // more blocks: the output is the alternative clip
  std::unique_ptr<const BlockRestorer> restorer;

public:
  explicit RestoreMotionBlocks(const Arguments& args) {
    const char* const name = "RestoreMotionBlocks";
    const ClipInfo& info = *args.clips[CLIP];
    if (!info.is_planar || info.is_rgb)
      error(name, "only Y and planar YUV(A) clips are supported");
    if (info.is_float || info.bits < 8 || info.bits > 16)
      error(name, "only 8-16 bit clips are supported");
    const bool has_chroma = info.plane_count == 3;
    if (has_chroma && (info.subsampling_w > 1 || info.subsampling_h > info.subsampling_w))
      error(name, "only 4:2:0, 4:2:2 and 4:4:4 chroma subsampling is supported");
    frames = check_clips(definition_of(name), args);

    if (args.clips[NEIGHBOUR] && args.clips[NEIGHBOUR2]) { // frame n of two clips
      before = NEIGHBOUR2;
      after = NEIGHBOUR;
      before_offset = after_offset = 0;
    }
    else { // n - 1 and n + 1 of one clip. NEIGHBOUR2 is not used without NEIGHBOUR
      before = after = args.clips[NEIGHBOUR] ? NEIGHBOUR : RESTORE;
      before_offset = -1;
      after_offset = 1;
    }
    alternative = args.clips[ALTERNATIVE] ? ALTERNATIVE : RESTORE;

    RestoreParams params;
    params.mthreshold = args.get_int("mthreshold", 160);
    params.noise = args.get_int("noise", 0);
    params.noisy = args.get_int("noisy", -1);
    params.dist = args.get_int("dist", 1);
    params.tolerance = args.get_int("tolerance", 12);
    params.dmode = args.get_int("dmode", 0);
    params.pthreshold = args.get_int("pthreshold", 10);
    params.cthreshold = args.get_int("cthreshold", params.pthreshold);
    if (params.dist < 0)
      error(name, "dist must not be negative");
    const bool grey = !has_chroma || args.get_bool("grey", false);
    show = has_chroma && args.get_bool("show", false);
    debug = args.get_bool("debug", false);

    const RestoreFormat format = { info.width, info.height, info.bits, !grey, info.subsampling_w, info.subsampling_h };
    restorer = std::make_unique<const BlockRestorer>(format, params, args.cpu);
    // gmthreshold percent of the blocks. 100: cannot be exceeded, more would only overflow
    limit = static_cast<int>(static_cast<int64_t>(std::min(args.get_int("gmthreshold", 80), 100)) * restorer->block_count() / 100);
  }

  FramePlan plan(int n) const override {
    if (n + before_offset < 0 || n + after_offset >= frames)
      return { { { { alternative, n } } }, 1, true };
    return { { { { CLIP, n }, { RESTORE, n }, { before, n + before_offset }, { after, n + after_offset } } }, 4, false };
  }

  int process(int n, FrameAccess& access) const override {
    BlockRestorer::State state(*restorer);
    const SrcFrame frame_before = access.source(REQUEST_BEFORE), frame_after = access.source(REQUEST_AFTER);
    restorer->detect(state, frame_before[0], frame_after[0]);
    // The postprocessing only adds blocks. The debug output has all of them
    if (state.total() > limit && !debug)
      return alternative;

    const DstFrame dst = access.output();
    restorer->restore(state, dst, access.source(REQUEST_RESTORE));
    if (debug) {
      const auto percent = [blocks = restorer->block_count()](int count) { return static_cast<int>(count * 100LL / blocks); };
      debug_printf("[%d] RemoveDirt: motion blocks = %4d(%2d%%), %4d(%2d%%), %4d(%2d%%), loops = %d\n", n,
        state.motion_blocks, percent(state.motion_blocks), state.dist_blocks, percent(state.dist_blocks),
        state.restored_blocks, percent(state.restored_blocks), state.loops);
    }
    if (state.total() > limit)
      return alternative;
    if (show)
      restorer->show(state, dst);
    return OUTPUT;
  }
};

// ------------------------------------------------------------
// SCSelect
// ------------------------------------------------------------

// The differences of the last used frames: with the frames in order each one is needed twice.
// The result does not depend on what is in it.
class DifferenceCache {
  static constexpr int SIZE = 64; // more than the frames which are in work at the same time
  struct Entry {
    int n = -1;
    int64_t difference = 0;
  };
  std::array<Entry, SIZE> entries;
  std::atomic_flag busy = ATOMIC_FLAG_INIT; // held for a few instructions

  class Lock {
    std::atomic_flag& flag;
  public:
    explicit Lock(std::atomic_flag& _flag) : flag(_flag) { while (flag.test_and_set(std::memory_order_acquire)) {} }
    ~Lock() { flag.clear(std::memory_order_release); }
    Lock(const Lock&) = delete;
    Lock& operator=(const Lock&) = delete;
  };

public:
  std::optional<int64_t> find(int n) {
    const Lock lock(busy);
    const Entry& entry = entries[n % SIZE];
    return entry.n == n ? std::optional<int64_t>(entry.difference) : std::nullopt;
  }
  void store(int n, int64_t difference) {
    const Lock lock(busy);
    entries[n % SIZE] = { n, difference };
  }
};

class SCSelect final : public Filter {
  enum Clip { CLIP, SCENE_BEGIN, SCENE_END, GLOBAL_MOTION };
  enum Request { CURRENT, PREVIOUS, NEXT };

  const ClipInfo info;
  const CpuFeatures cpu;
  const double dfactor;
  const bool debug;
  mutable DifferenceCache cache;

  // between the frames n and n + 1. a, b: their indices in the plan
  int64_t difference(int n, FrameAccess& access, Request a, Request b) const {
    if (const std::optional<int64_t> known = cache.find(n))
      return *known;
    const SrcFrame frame_a = access.source(a), frame_b = access.source(b);
    int64_t sum = 0;
    for (int i = 0; i < (info.is_rgb ? 3 : 1); ++i)
      sum += plane_difference(frame_a[i], frame_b[i], info.width, info.height, info.bits, cpu);
    cache.store(n, sum);
    return sum;
  }

  int selected(int n, Clip clip) const {
    if (debug)
      debug_printf("[%d] SCSelect: %s\n", n, clip == SCENE_BEGIN ? "scene begin" : clip == SCENE_END ? "scene end" : "global motion");
    return clip;
  }

public:
  explicit SCSelect(const Arguments& args) : info(*args.clips[CLIP]), cpu(args.cpu), dfactor(args.find("dfactor").value_or(4.0)),
    debug(args.get_bool("debug", false)) {
    const char* const name = "SCSelect";
    if (!info.is_planar)
      error(name, "only Y, planar YUV(A) and planar RGB(A) clips are supported");
    if (info.is_float ? info.bits != 32 : info.bits < 8 || info.bits > 16)
      error(name, "only 8-16 bit and 32 bit float clips are supported");
    frames = check_clips(definition_of(name), args);
  }

  FramePlan plan(int n) const override {
    if (n == 0)
      return { { { { selected(n, SCENE_BEGIN), n } } }, 1, true };
    if (n >= frames - 1) // the last frame has no next one
      return { { { { selected(n, SCENE_END), n } } }, 1, true };
    return { { { { CLIP, n }, { CLIP, n - 1 }, { CLIP, n + 1 } } }, 3, false };
  }

  int process(int n, FrameAccess& access) const override {
    const int64_t previous = difference(n - 1, access, PREVIOUS, CURRENT);
    const int64_t next = difference(n, access, CURRENT, NEXT);
    if (dfactor * previous < next)
      return selected(n, SCENE_END);
    if (dfactor * next < previous)
      return selected(n, SCENE_BEGIN);
    return selected(n, GLOBAL_MOTION);
  }
};

template<class FILTER>
std::unique_ptr<Filter> create(const Arguments& args) { return std::make_unique<FILTER>(args); }

} // namespace

// The order of the parameters is the one of the scripts: do not change it
const std::array<FilterDefinition, 2>& filter_definitions() {
  static const std::array<FilterDefinition, 2> definitions = { {
    { "SCSelect",
      { { "clip", 'c', false }, { "sbegin", 'c', false }, { "send", 'c', false }, { "gmotion", 'c', false },
        { "dfactor", 'f', true }, { "debug", 'b', true },
        { "planar", 'b', true, true }, { "cache", 'i', true, true }, { "gcache", 'i', true, true } },
      create<SCSelect> },
    { "RestoreMotionBlocks",
      { { "clip", 'c', false }, { "restore", 'c', false }, { "neighbour", 'c', true }, { "neighbour2", 'c', true },
        { "alternative", 'c', true }, { "planar", 'b', true, true }, { "show", 'b', true }, { "debug", 'b', true },
        { "gmthreshold", 'i', true }, { "mthreshold", 'i', true }, { "noise", 'i', true }, { "noisy", 'i', true },
        { "dist", 'i', true }, { "tolerance", 'i', true }, { "dmode", 'i', true }, { "pthreshold", 'i', true },
        { "cthreshold", 'i', true }, { "grey", 'b', true } },
      create<RestoreMotionBlocks> }
  } };
  return definitions;
}

} // namespace removedirt
