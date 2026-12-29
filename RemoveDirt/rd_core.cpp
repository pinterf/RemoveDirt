// RemoveDirt: the processing of a frame, no AviSynth or VapourSynth dependency.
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

#include "rd_core.h"
#include "rd_kernels.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace removedirt {

// ------------------------------------------------------------
// Kernels in C
// ------------------------------------------------------------

namespace {

template<typename pixel_t, BlockMetric METRIC>
void block_row_c(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result) {
  for (int i = 0; i < count; ++i) {
    const uint8_t* row_a = a.ptr + i * BLOCK_SIZE * sizeof(pixel_t);
    const uint8_t* row_b = b.ptr + i * BLOCK_SIZE * sizeof(pixel_t);
    uint32_t sum = 0;
    for (int y = 0; y < BLOCK_SIZE; ++y) {
      const pixel_t* pa = reinterpret_cast<const pixel_t*>(row_a);
      const pixel_t* pb = reinterpret_cast<const pixel_t*>(row_b);
      for (int x = 0; x < BLOCK_SIZE; ++x) {
        const int difference = std::abs(pa[x] - pb[x]);
        if constexpr (METRIC == SAD)
          sum += difference;
        else if constexpr (METRIC == NOISE_SAD)
          sum += std::max(difference - noise, 0);
        else
          sum += difference > noise;
      }
      row_a += a.pitch;
      row_b += b.pitch;
    }
    result[i] = sum;
  }
}

template<typename pixel_t>
int64_t plane_sad_c(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  int64_t sum = 0;
  for (int y = 0; y < height; ++y) {
    const pixel_t* pa = reinterpret_cast<const pixel_t*>(a.ptr + y * a.pitch);
    const pixel_t* pb = reinterpret_cast<const pixel_t*>(b.ptr + y * b.pitch);
    for (int x = 0; x < width; ++x)
      sum += std::abs(pa[x] - pb[x]);
  }
  return sum;
}

double plane_sad_float_c(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  double sum = 0;
  for (int y = 0; y < height; ++y) {
    const float* pa = reinterpret_cast<const float*>(a.ptr + y * a.pitch);
    const float* pb = reinterpret_cast<const float*>(b.ptr + y * b.pitch);
    float lanes[FLOAT_LANES] = {};
    for (int x = 0; x < width; ++x)
      lanes[x % FLOAT_LANES] += std::fabs(pa[x] - pb[x]);
    sum += add_float_lanes(lanes);
  }
  return sum;
}

} // namespace

const Kernels kernels_c = {
  { { block_row_c<uint8_t, SAD>, block_row_c<uint8_t, NOISE_SAD>, block_row_c<uint8_t, NOISY_PIXELS> },
    { block_row_c<uint16_t, SAD>, block_row_c<uint16_t, NOISE_SAD>, block_row_c<uint16_t, NOISY_PIXELS> } },
  { plane_sad_c<uint8_t>, plane_sad_c<uint16_t> },
  plane_sad_float_c
};

const Kernels& select_kernels(const CpuFeatures& cpu) {
#ifdef INTEL_INTRINSICS
  if (cpu.avx2)
    return kernels_avx2;
  if (cpu.sse2)
    return kernels_sse2;
#endif
#ifdef NEON_INTRINSICS
  if (cpu.neon)
    return kernels_neon;
#endif
  (void)cpu;
  return kernels_c;
}

int64_t plane_difference(const SrcPlane& a, const SrcPlane& b, int width, int height, int bits, const CpuFeatures& cpu) {
  const Kernels& kernels = select_kernels(cpu);
  if (bits == 32)
    return static_cast<int64_t>(kernels.plane_sad_float(a, b, width, height) * 255);
  return kernels.plane_sad[bits > 8](a, b, width, height);
}

// ------------------------------------------------------------
// BlockRestorer
// ------------------------------------------------------------

namespace {

// Flags of a block
constexpr uint8_t MOTION = 1;     // difference over the threshold
constexpr uint8_t NEIGHBOUR = 2;  // enough blocks with motion around it
constexpr uint8_t RESTORED = 4;   // marked in the postprocessing
constexpr uint8_t TO_RESTORE = 8; // set together with each of them, until the block is restored
constexpr uint8_t MARGIN = 16;    // outside of the frame: not 0, so it is never restored
constexpr uint8_t MOTION_FLAGS = MOTION | TO_RESTORE;
constexpr uint8_t NEIGHBOUR_FLAGS = NEIGHBOUR | TO_RESTORE;
constexpr uint8_t RESTORED_FLAGS = RESTORED | TO_RESTORE;

constexpr size_t ALIGNMENT = 64;
constexpr size_t align(size_t size) { return (size + ALIGNMENT - 1) / ALIGNMENT * ALIGNMENT; }

// An 8x8 block where only width x height pixels exist: the missing ones are the repeated last column and row
template<typename pixel_t>
struct PaddedBlock {
  pixel_t data[BLOCK_SIZE][BLOCK_SIZE];

  PaddedBlock(const uint8_t* src, ptrdiff_t pitch, int width, int height) {
    for (int y = 0; y < BLOCK_SIZE; ++y) {
      const pixel_t* line = reinterpret_cast<const pixel_t*>(src + pitch * std::min(y, height - 1));
      for (int x = 0; x < BLOCK_SIZE; ++x)
        data[y][x] = line[std::min(x, width - 1)];
    }
  }
  SrcPlane plane() const { return { reinterpret_cast<const uint8_t*>(data), sizeof(data[0]) }; }
};

// Sum of the absolute differences between the two sides of an edge with SIZE pixels.
// p: the first pixel on one side, across: to the other side, along: to the next pixel, in bytes.
// In an incomplete block only the first "existing" pixels are there, the last one is repeated.
template<typename pixel_t, int SIZE>
inline int edge_difference(const uint8_t* p, ptrdiff_t across, ptrdiff_t along, int existing) {
  const auto difference = [=](int i) {
    const uint8_t* const pixel = p + i * along;
    return std::abs(*reinterpret_cast<const pixel_t*>(pixel) - *reinterpret_cast<const pixel_t*>(pixel + across));
  };
  int sum = 0;
  if (existing == SIZE) { // the usual case, with a constant number of pixels
    for (int i = 0; i < SIZE; ++i)
      sum += difference(i);
    return sum;
  }
  for (int i = 0; i < existing; ++i)
    sum += difference(i);
  return sum + (SIZE - existing) * difference(existing - 1);
}

template<int ROW_SIZE, int HEIGHT>
inline void copy_block(uint8_t* dst, ptrdiff_t dst_pitch, const uint8_t* src, ptrdiff_t src_pitch, int row_size, int height) {
  if (row_size == ROW_SIZE && height == HEIGHT)
    for (int y = 0; y < HEIGHT; ++y)
      memcpy(dst + y * dst_pitch, src + y * src_pitch, ROW_SIZE);
  else
    for (int y = 0; y < height; ++y)
      memcpy(dst + y * dst_pitch, src + y * src_pitch, row_size);
}

template<typename pixel_t>
void fill_block(const DstPlane& dst, int x, int y, int width, int height, int value) {
  for (int i = 0; i < height; ++i)
    std::fill_n(reinterpret_cast<pixel_t*>(dst.ptr + (y + i) * dst.pitch) + x, width, static_cast<pixel_t>(value));
}

// Above any difference in 8 bits, and does not overflow when it is scaled
constexpr int MAX_PARAMETER = 1 << 20;

int scale_edge_threshold(int threshold, int bits) {
  return std::clamp(threshold, -MAX_PARAMETER, MAX_PARAMETER) * (1 << (bits - 8));
}

} // namespace

BlockRestorer::State::State(const BlockRestorer& restorer) {
  const size_t flags_size = static_cast<size_t>(restorer.line()) * (restorer.blocks_y + 2);
  const size_t sums_size = sizeof(uint32_t) * restorer.block_count();
  const size_t row_size = sizeof(uint32_t) * restorer.blocks_x;
  // aligned by hand: the aligned operator new of C++17 is not available with every compiler and target
  memory.reset(new uint8_t[align(flags_size) + align(sums_size) + row_size + ALIGNMENT - 1]);
  uint8_t* const area = memory.get() + (ALIGNMENT - reinterpret_cast<uintptr_t>(memory.get()) % ALIGNMENT) % ALIGNMENT;
  memset(area, MARGIN, flags_size);
  flags = area + restorer.line();
  sums = reinterpret_cast<uint32_t*>(area + align(flags_size));
  row = reinterpret_cast<uint32_t*>(area + align(flags_size) + align(sums_size));
}

BlockRestorer::BlockRestorer(const RestoreFormat& _format, const RestoreParams& params, const CpuFeatures& cpu) : format(_format) {
  const int shift = format.bits - 8;
  pixel_size = format.bits == 8 ? 1 : 2;
  blocks_x = (format.width + BLOCK_SIZE - 1) / BLOCK_SIZE;
  blocks_y = (format.height + BLOCK_SIZE - 1) / BLOCK_SIZE;
  last_width = format.width - (blocks_x - 1) * BLOCK_SIZE;
  last_height = format.height - (blocks_y - 1) * BLOCK_SIZE;

  // Phase 1
  noise = std::clamp(params.noise, 0, 255) << shift;
  BlockMetric metric = noise > 0 ? NOISE_SAD : SAD;
  // negative: no motion blocks at all
  threshold = params.mthreshold < 0 ? UINT32_MAX : static_cast<uint32_t>(std::min(params.mthreshold, MAX_PARAMETER)) << shift;
  if (noise > 0 && params.noisy >= 0) {
    metric = NOISY_PIXELS;
    threshold = params.noisy; // number of pixels, not scaled
  }
  block_row = select_kernels(cpu).block_row[format.bits > 8][metric];

  // Phase 2
  dist = std::clamp(params.dist, 0, 65535); // larger than any frame
  dmode = params.dmode >= 0 && params.dmode <= 2 ? params.dmode : 0;
  const uint32_t percent = params.tolerance >= 0 && params.tolerance <= 100 ? params.tolerance : 100;
  if (percent == 0) {
    if (dmode == 2)
      dist = 0;
    dmode = 0;
  }
  const uint64_t window = 2 * static_cast<uint64_t>(dist) + 1;
  tolerance = static_cast<uint32_t>(std::min<uint64_t>(window * window * percent / 100, UINT32_MAX));

  // Phase 3
  pthreshold = scale_edge_threshold(params.pthreshold, format.bits);
  const int cthreshold = scale_edge_threshold(params.cthreshold, format.bits);
  // It is for 4:2:0. The other formats have longer edges
  cthreshold_h = cthreshold * 2 >> format.subsampling_w;
  cthreshold_v = cthreshold * 2 >> format.subsampling_h;
  restore_function = format.bits == 8 ? select_restore<uint8_t>() : select_restore<uint16_t>();
}

void BlockRestorer::detect(State& state, const SrcPlane& before, const SrcPlane& after) const {
  mark_motion(state, before, after);
  if (dist > 0) {
    mark_neighbours(state);
    apply_dmode(state);
  }
}

void BlockRestorer::mark_motion(State& state, const SrcPlane& before, const SrcPlane& after) const {
  // An incomplete block, alone
  const auto padded_difference = [&](int x, int y) {
    const ptrdiff_t offset = static_cast<ptrdiff_t>(x) * BLOCK_SIZE * pixel_size;
    const uint8_t* const a = before.ptr + y * BLOCK_SIZE * before.pitch + offset;
    const uint8_t* const b = after.ptr + y * BLOCK_SIZE * after.pitch + offset;
    const int width = block_width(x), height = block_height(y);
    uint32_t difference;
    if (pixel_size == 1)
      block_row(PaddedBlock<uint8_t>(a, before.pitch, width, height).plane(),
        PaddedBlock<uint8_t>(b, after.pitch, width, height).plane(), 1, noise, &difference);
    else
      block_row(PaddedBlock<uint16_t>(a, before.pitch, width, height).plane(),
        PaddedBlock<uint16_t>(b, after.pitch, width, height).plane(), 1, noise, &difference);
    return difference;
  };

  uint8_t* flags = state.flags;
  for (int y = 0; y < blocks_y; ++y, flags += line()) {
    const int complete = block_height(y) < BLOCK_SIZE ? 0 : last_width < BLOCK_SIZE ? blocks_x - 1 : blocks_x;
    if (complete > 0)
      block_row({ before.ptr + y * BLOCK_SIZE * before.pitch, before.pitch }, { after.ptr + y * BLOCK_SIZE * after.pitch, after.pitch },
        complete, noise, state.row);
    for (int x = complete; x < blocks_x; ++x)
      state.row[x] = padded_difference(x, y);

    int count = 0;
    for (int x = 0; x < blocks_x; ++x) {
      const bool motion = state.row[x] >= threshold;
      flags[x] = motion ? MOTION_FLAGS : 0;
      count += motion;
    }
    state.motion_blocks += count;
  }
}

// Counts the blocks with motion in a window of (2 * dist + 1) x (2 * dist + 1) blocks around each block, and sets NEIGHBOUR
// where there are more than the tolerance. First the rows, then the columns, with moving sums: the time does not depend on
// dist. The window is cut at the edges of the frame, it can also be larger than the frame.
void BlockRestorer::mark_neighbours(State& state) const {
  for (int y = 0; y < blocks_y; ++y) {
    const uint8_t* const flags = state.flags + static_cast<ptrdiff_t>(y) * line();
    uint32_t* const sums = state.sums + static_cast<ptrdiff_t>(y) * blocks_x;
    uint32_t sum = 0;
    for (int x = 0; x < std::min(dist, blocks_x); ++x)
      sum += flags[x] & MOTION;
    for (int x = 0; x < blocks_x; ++x) {
      if (x + dist < blocks_x)
        sum += flags[x + dist] & MOTION;
      if (x > dist)
        sum -= flags[x - dist - 1] & MOTION;
      sums[x] = sum;
    }
  }

  uint32_t* const columns = state.row;
  std::fill_n(columns, blocks_x, 0u);
  const auto add_line = [&](int y) {
    const uint32_t* const sums = state.sums + static_cast<ptrdiff_t>(y) * blocks_x;
    for (int x = 0; x < blocks_x; ++x)
      columns[x] += sums[x];
  };
  const auto subtract_line = [&](int y) {
    const uint32_t* const sums = state.sums + static_cast<ptrdiff_t>(y) * blocks_x;
    for (int x = 0; x < blocks_x; ++x)
      columns[x] -= sums[x];
  };

  for (int y = 0; y < std::min(dist, blocks_y); ++y)
    add_line(y);
  for (int y = 0; y < blocks_y; ++y) {
    if (y + dist < blocks_y)
      add_line(y + dist);
    if (y > dist)
      subtract_line(y - dist - 1);
    uint8_t* const flags = state.flags + static_cast<ptrdiff_t>(y) * line();
    for (int x = 0; x < blocks_x; ++x)
      if (columns[x] > tolerance)
        flags[x] |= NEIGHBOUR_FLAGS;
  }
}

// Which blocks remain marked. 0: both kinds, 1: the ones with enough motion around them, 2: only if they also have motion
void BlockRestorer::apply_dmode(State& state) const {
  uint8_t* flags = state.flags;
  for (int y = 0; y < blocks_y; ++y, flags += line())
    for (int x = 0; x < blocks_x; ++x) {
      const bool motion = flags[x] & MOTION, neighbour = flags[x] & NEIGHBOUR;
      if (motion && !neighbour && dmode != 0) {
        flags[x] = 0;
        --state.dist_blocks;
      }
      else if (neighbour && !motion) {
        if (dmode == 2)
          flags[x] = 0;
        else
          ++state.dist_blocks;
      }
    }
}

namespace {

// The edges of a block of WIDTH x HEIGHT pixels in one plane
template<typename pixel_t, int WIDTH, int HEIGHT>
struct BlockEdges {
  static constexpr int PIXEL = sizeof(pixel_t);

  template<class PLANE>
  static auto address(const PLANE& plane, int block_x, int block_y) {
    return plane.ptr + static_cast<ptrdiff_t>(block_y) * HEIGHT * plane.pitch + static_cast<ptrdiff_t>(block_x) * WIDTH * PIXEL;
  }
  // x: the column on the left side of the edge, height: the existing part
  template<class PLANE>
  static int vertical(const PLANE& plane, int block_x, int block_y, int x, int height) {
    return edge_difference<pixel_t, HEIGHT>(address(plane, block_x, block_y) + x * PIXEL, PIXEL, plane.pitch, height);
  }
  // y: the line above the edge
  template<class PLANE>
  static int horizontal(const PLANE& plane, int block_x, int block_y, int y, int width) {
    return edge_difference<pixel_t, WIDTH>(address(plane, block_x, block_y) + y * plane.pitch, plane.pitch, PIXEL, width);
  }
  static void copy(const DstPlane& dst, const SrcPlane& src, int block_x, int block_y, int width, int height) {
    copy_block<WIDTH * PIXEL, HEIGHT>(address(dst, block_x, block_y), dst.pitch, address(src, block_x, block_y), src.pitch,
      width * PIXEL, height);
  }
};

// Is TO_RESTORE set in one of 8 blocks? Most of the passes find only a few of them
inline bool any_to_restore(const uint8_t* flags) {
  uint64_t eight;
  memcpy(&eight, flags, sizeof(eight));
  return (eight & 0x0101010101010101ull * TO_RESTORE) != 0;
}

} // namespace

template<typename pixel_t, int SUB_W, int SUB_H, bool CHROMA>
void BlockRestorer::restore_blocks(State& state, const DstFrame& dst, const SrcFrame& src) const {
  using Luma = BlockEdges<pixel_t, BLOCK_SIZE, BLOCK_SIZE>;
  using Chroma = BlockEdges<pixel_t, (BLOCK_SIZE >> SUB_W), (BLOCK_SIZE >> SUB_H)>;

  // Is there a visible edge in dst, compared to the same place in src?
  const auto left_or_right = [&](int x, int y, int column, int column_uv, int height) {
    if (Luma::vertical(dst[0], x, y, column, height) > Luma::vertical(src[0], x, y, column, height) + pthreshold)
      return true;
    if (!CHROMA)
      return false;
    height >>= SUB_H;
    return Chroma::vertical(dst[1], x, y, column_uv, height) + Chroma::vertical(dst[2], x, y, column_uv, height) >
      Chroma::vertical(src[1], x, y, column_uv, height) + Chroma::vertical(src[2], x, y, column_uv, height) + cthreshold_v;
  };
  const auto above_or_below = [&](int x, int y, int line, int line_uv, int width) {
    if (Luma::horizontal(dst[0], x, y, line, width) > Luma::horizontal(src[0], x, y, line, width) + pthreshold)
      return true;
    if (!CHROMA)
      return false;
    width >>= SUB_W;
    return Chroma::horizontal(dst[1], x, y, line_uv, width) + Chroma::horizontal(dst[2], x, y, line_uv, width) >
      Chroma::horizontal(src[1], x, y, line_uv, width) + Chroma::horizontal(src[2], x, y, line_uv, width) + cthreshold_h;
  };

  // A restored block can make an edge at blocks which were already visited: repeated until nothing changes
  int marked;
  do {
    marked = 0;
    ++state.loops;
    uint8_t* flags = state.flags;
    for (int y = 0; y < blocks_y; ++y, flags += line()) {
      const int height = block_height(y);
      for (int x = 0; x < blocks_x; ++x) {
        if (x + 8 <= blocks_x && !any_to_restore(flags + x)) {
          x += 7;
          continue;
        }
        if (!(flags[x] & TO_RESTORE))
          continue;
        const int width = block_width(x);
        Luma::copy(dst[0], src[0], x, y, width, height);
        if (CHROMA)
          for (int i = 1; i < 3; ++i)
            Chroma::copy(dst[i], src[i], x, y, width >> SUB_W, height >> SUB_H);
        flags[x] &= ~TO_RESTORE;

        // the four neighbours, if they are not marked yet
        const auto mark = [&](uint8_t& flag) {
          flag = RESTORED_FLAGS;
          ++marked;
        };
        if (flags[x - 1] == 0 && left_or_right(x, y, -1, -1, height))
          mark(flags[x - 1]);
        if (flags[x + 1] == 0 && left_or_right(x, y, BLOCK_SIZE - 1, (BLOCK_SIZE >> SUB_W) - 1, height))
          mark(flags[x + 1]);
        if (flags[x - line()] == 0 && above_or_below(x, y, -1, -1, width))
          mark(flags[x - line()]);
        if (flags[x + line()] == 0 && above_or_below(x, y, BLOCK_SIZE - 1, (BLOCK_SIZE >> SUB_H) - 1, width))
          mark(flags[x + line()]);
      }
    }
    state.restored_blocks += marked;
  } while (marked != 0);
}

template<typename pixel_t>
BlockRestorer::RestoreFunction BlockRestorer::select_restore() const {
  if (!format.chroma)
    return &BlockRestorer::restore_blocks<pixel_t, 0, 0, false>;
  if (format.subsampling_h == 1)
    return &BlockRestorer::restore_blocks<pixel_t, 1, 1, true>; // 4:2:0
  if (format.subsampling_w == 1)
    return &BlockRestorer::restore_blocks<pixel_t, 1, 0, true>; // 4:2:2
  return &BlockRestorer::restore_blocks<pixel_t, 0, 0, true>; // 4:4:4
}

void BlockRestorer::show(const State& state, const DstFrame& dst) const {
  struct Colour { int u, v; };
  constexpr Colour GREEN{ 54, 34 }, RED{ 90, 240 }, BLUE{ 240, 110 };

  const int shift = format.bits - 8;
  const int width_uv = BLOCK_SIZE >> format.subsampling_w, height_uv = BLOCK_SIZE >> format.subsampling_h;
  const uint8_t* flags = state.flags;
  for (int y = 0; y < blocks_y; ++y, flags += line())
    for (int x = 0; x < blocks_x; ++x) {
      if (flags[x] == 0)
        continue;
      const Colour colour = flags[x] & RESTORED ? BLUE : flags[x] & MOTION ? RED : GREEN;
      const int width = block_width(x) >> format.subsampling_w, height = block_height(y) >> format.subsampling_h;
      for (int i = 1; i < 3; ++i) {
        const int value = (i == 1 ? colour.u : colour.v) << shift;
        if (pixel_size == 1)
          fill_block<uint8_t>(dst[i], x * width_uv, y * height_uv, width, height, value);
        else
          fill_block<uint16_t>(dst[i], x * width_uv, y * height_uv, width, height, value);
      }
    }
}

} // namespace removedirt
