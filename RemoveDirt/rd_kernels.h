// RemoveDirt: the functions which have SIMD versions. All versions have the same result.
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

#ifndef RD_KERNELS_H
#define RD_KERNELS_H

#include "rd_core.h"

namespace removedirt {

// The difference of two 8x8 blocks
enum BlockMetric {
  SAD,          // sum of the absolute differences
  NOISE_SAD,    // sum of what is over the noise
  NOISY_PIXELS, // number of the pixels with a difference over the noise
  BLOCK_METRICS
};

struct Kernels {
  // A row of complete blocks at once: psadbw and its relatives have several blocks in a register.
  // 0: 8 bit, 1: 10 - 16 bit. noise: not more than the pixel type can hold
  void (*block_row[2][BLOCK_METRICS])(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result);
  // 0: 8 bit, 1: 10 - 16 bit
  int64_t (*plane_sad[2])(const SrcPlane& a, const SrcPlane& b, int width, int height);
  double (*plane_sad_float)(const SrcPlane& a, const SrcPlane& b, int width, int height);
};

// Float sums depend on the order of adding. Every version has FLOAT_LANES sums in a line: pixel x belongs to sum
// x % FLOAT_LANES, and this function adds them.
constexpr int FLOAT_LANES = 8;
inline float add_float_lanes(const float* s) {
  return ((s[0] + s[4]) + (s[2] + s[6])) + ((s[1] + s[5]) + (s[3] + s[7]));
}

extern const Kernels kernels_c;
#ifdef INTEL_INTRINSICS
extern const Kernels kernels_sse2;
extern const Kernels kernels_avx2;
#endif
#ifdef NEON_INTRINSICS
extern const Kernels kernels_neon;
#endif

const Kernels& select_kernels(const CpuFeatures& cpu);

} // namespace removedirt

#endif // RD_KERNELS_H
