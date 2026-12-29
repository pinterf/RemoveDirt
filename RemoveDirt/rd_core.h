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

#ifndef RD_CORE_H
#define RD_CORE_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace removedirt {

struct SrcPlane {
  const uint8_t* ptr;
  ptrdiff_t pitch; // in bytes
};

struct DstPlane {
  uint8_t* ptr;
  ptrdiff_t pitch;
};

using SrcFrame = std::array<SrcPlane, 3>; // Y, U, V or R, G, B
using DstFrame = std::array<DstPlane, 3>;

struct CpuFeatures {
  bool sse2;
  bool avx2;
  bool neon;
};

// Sum of the absolute differences of two planes. bits: 8 - 16, or 32: float, where the sum is multiplied by 255
int64_t plane_difference(const SrcPlane& a, const SrcPlane& b, int width, int height, int bits, const CpuFeatures& cpu);

constexpr int BLOCK_SIZE = 8;

struct RestoreFormat {
  int width;
  int height;
  int bits;                         // 8 - 16
  bool chroma;                      // U and V are processed
  int subsampling_w, subsampling_h; // of U and V, log2. 4:2:0, 4:2:2 and 4:4:4
};

// As in the script: for 8 bit pixels, they are scaled to the bit depth here
struct RestoreParams {
  int mthreshold;
  int noise;
  int noisy;
  int dist;
  int tolerance;
  int dmode;
  int pthreshold;
  int cthreshold;
};

// RestoreMotionBlocks: finds the blocks with motion between two frames, and restores them in a third one
class BlockRestorer {
public:
  // The working data of one frame. It does not belong to the BlockRestorer, which is constant after its construction:
  // any number of frames can be processed at the same time
  class State {
    friend class BlockRestorer;
    std::unique_ptr<uint8_t[]> memory; // one allocation for all
    uint8_t* flags;       // of the blocks. Lines of blocks_x + 1, with a margin on each side, see BlockRestorer::line()
    uint32_t* sums;       // blocks_x * blocks_y, for mark_neighbours
    uint32_t* row;        // blocks_x, the differences of a row of blocks, or the column sums of mark_neighbours

  public:
    explicit State(const BlockRestorer& restorer);

    int motion_blocks = 0;
    int dist_blocks = 0; // marked because of their neighbours, minus the ones where the motion flag was removed
    int restored_blocks = 0; // in the postprocessing
    int loops = 0;

    int total() const { return motion_blocks + dist_blocks + restored_blocks; }
  };

  BlockRestorer(const RestoreFormat& format, const RestoreParams& params, const CpuFeatures& cpu);

  int block_count() const { return blocks_x * blocks_y; }

  // Phase 1 and 2: marks the blocks. The planes are Y
  void detect(State& state, const SrcPlane& before, const SrcPlane& after) const;
  // Phase 3: copies the marked blocks from src to dst, and the blocks next to them where this makes a visible edge.
  // It only adds to State::total()
  void restore(State& state, const DstFrame& dst, const SrcFrame& src) const { (this->*restore_function)(state, dst, src); }
  // Colours the chroma of the restored blocks
  void show(const State& state, const DstFrame& dst) const;

private:
  using BlockRowFunction = void (*)(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result);
  using RestoreFunction = void (BlockRestorer::*)(State& state, const DstFrame& dst, const SrcFrame& src) const;

  RestoreFormat format;
  int pixel_size;
  int blocks_x, blocks_y;      // the last ones in a line and in a column can be incomplete
  int last_width, last_height; // their existing pixels: 1 - 8
  int noise;
  uint32_t threshold; // of the block difference
  int dist;
  uint32_t tolerance; // number of blocks in the window
  int dmode;
  int pthreshold;
  int cthreshold_h, cthreshold_v; // for horizontal and vertical edges
  BlockRowFunction block_row;
  RestoreFunction restore_function;

  int line() const { return blocks_x + 1; } // of the flags
  int block_width(int x) const { return x == blocks_x - 1 ? last_width : BLOCK_SIZE; }
  int block_height(int y) const { return y == blocks_y - 1 ? last_height : BLOCK_SIZE; }

  void mark_motion(State& state, const SrcPlane& before, const SrcPlane& after) const;
  void mark_neighbours(State& state) const;
  void apply_dmode(State& state) const;
  template<typename pixel_t, int SUB_W, int SUB_H, bool CHROMA>
  void restore_blocks(State& state, const DstFrame& dst, const SrcFrame& src) const;
  template<typename pixel_t>
  RestoreFunction select_restore() const;
};

} // namespace removedirt

#endif // RD_CORE_H
