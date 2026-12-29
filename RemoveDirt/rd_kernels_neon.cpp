// RemoveDirt: NEON (aarch64)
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

#ifdef NEON_INTRINSICS

#include "rd_kernels.h"

#include <arm_neon.h>
#include <cstdlib>

namespace removedirt {

namespace {

// A register is a line of two blocks
template<BlockMetric METRIC>
void block_row_8(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result) {
  const uint8x16_t noise_8 = vdupq_n_u8(static_cast<uint8_t>(noise));

  const auto two_blocks = [&](int i, auto load_line) {
    const uint8_t* pa = a.ptr + i * BLOCK_SIZE;
    const uint8_t* pb = b.ptr + i * BLOCK_SIZE;
    uint16x8_t sum = vdupq_n_u16(0); // 8 lines * 2 pixels: 16 bits are enough
    uint8x16_t pixels = vdupq_n_u8(0);
    for (int y = 0; y < BLOCK_SIZE; ++y, pa += a.pitch, pb += b.pitch) {
      const uint8x16_t difference = vabdq_u8(load_line(pa), load_line(pb));
      if constexpr (METRIC == SAD)
        sum = vpadalq_u8(sum, difference);
      else if constexpr (METRIC == NOISE_SAD)
        sum = vpadalq_u8(sum, vqsubq_u8(difference, noise_8));
      else
        pixels = vsubq_u8(pixels, vcgtq_u8(difference, noise_8));
    }
    if constexpr (METRIC == NOISY_PIXELS)
      sum = vpaddlq_u8(pixels);
    return vpaddlq_u32(vpaddlq_u16(sum));
  };

  int i = 0;
  for (; i + 2 <= count; i += 2) {
    const uint64x2_t sum = two_blocks(i, [](const uint8_t* p) { return vld1q_u8(p); });
    vst1_u32(result + i, vmovn_u64(sum));
  }
  if (i < count) {
    const uint64x2_t sum = two_blocks(i, [](const uint8_t* p) { return vcombine_u8(vld1_u8(p), vdup_n_u8(0)); });
    result[i] = static_cast<uint32_t>(vgetq_lane_u64(sum, 0));
  }
}

inline uint16x8_t load_16(const uint8_t* p) { return vld1q_u16(reinterpret_cast<const uint16_t*>(p)); }

// A register is a line of one block
template<BlockMetric METRIC>
void block_row_16(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result) {
  const uint16x8_t noise_16 = vdupq_n_u16(static_cast<uint16_t>(noise));

  for (int i = 0; i < count; ++i) {
    const uint8_t* pa = a.ptr + i * BLOCK_SIZE * 2;
    const uint8_t* pb = b.ptr + i * BLOCK_SIZE * 2;
    uint32x4_t sum = vdupq_n_u32(0);
    uint16x8_t pixels = vdupq_n_u16(0);
    for (int y = 0; y < BLOCK_SIZE; ++y, pa += a.pitch, pb += b.pitch) {
      const uint16x8_t difference = vabdq_u16(load_16(pa), load_16(pb));
      if constexpr (METRIC == SAD)
        sum = vpadalq_u16(sum, difference);
      else if constexpr (METRIC == NOISE_SAD)
        sum = vpadalq_u16(sum, vqsubq_u16(difference, noise_16));
      else
        pixels = vsubq_u16(pixels, vcgtq_u16(difference, noise_16));
    }
    result[i] = METRIC == NOISY_PIXELS ? vaddvq_u16(pixels) : vaddvq_u32(sum);
  }
}

int64_t plane_sad_8(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  int64_t sum = 0;
  for (int y = 0; y < height; ++y) {
    const uint8_t* const pa = a.ptr + y * a.pitch;
    const uint8_t* const pb = b.ptr + y * b.pitch;
    uint32x4_t sum_0 = vdupq_n_u32(0), sum_1 = vdupq_n_u32(0); // two independent sums, because of the latency
    int x = 0;
    for (; x + 32 <= width; x += 32) {
      sum_0 = vpadalq_u16(sum_0, vpaddlq_u8(vabdq_u8(vld1q_u8(pa + x), vld1q_u8(pb + x))));
      sum_1 = vpadalq_u16(sum_1, vpaddlq_u8(vabdq_u8(vld1q_u8(pa + x + 16), vld1q_u8(pb + x + 16))));
    }
    sum += vaddlvq_u32(sum_0) + vaddlvq_u32(sum_1);
    for (; x < width; ++x)
      sum += std::abs(pa[x] - pb[x]);
  }
  return sum;
}

int64_t plane_sad_16(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  int64_t sum = 0;
  for (int y = 0; y < height; ++y) {
    const uint8_t* const pa = a.ptr + y * a.pitch;
    const uint8_t* const pb = b.ptr + y * b.pitch;
    uint32x4_t sum_0 = vdupq_n_u32(0), sum_1 = vdupq_n_u32(0);
    int x = 0;
    for (; x + 16 <= width; x += 16) {
      sum_0 = vpadalq_u16(sum_0, vabdq_u16(load_16(pa + x * 2), load_16(pb + x * 2)));
      sum_1 = vpadalq_u16(sum_1, vabdq_u16(load_16(pa + x * 2 + 16), load_16(pb + x * 2 + 16)));
    }
    sum += vaddlvq_u32(sum_0) + vaddlvq_u32(sum_1);
    for (; x < width; ++x)
      sum += std::abs(reinterpret_cast<const uint16_t*>(pa)[x] - reinterpret_cast<const uint16_t*>(pb)[x]);
  }
  return sum;
}

double plane_sad_float(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  double sum = 0;
  for (int y = 0; y < height; ++y) {
    const float* const pa = reinterpret_cast<const float*>(a.ptr + y * a.pitch);
    const float* const pb = reinterpret_cast<const float*>(b.ptr + y * b.pitch);
    float32x4_t lanes_0 = vdupq_n_f32(0), lanes_4 = vdupq_n_f32(0);
    int x = 0;
    for (; x + FLOAT_LANES <= width; x += FLOAT_LANES) {
      lanes_0 = vaddq_f32(lanes_0, vabdq_f32(vld1q_f32(pa + x), vld1q_f32(pb + x)));
      lanes_4 = vaddq_f32(lanes_4, vabdq_f32(vld1q_f32(pa + x + 4), vld1q_f32(pb + x + 4)));
    }
    float lanes[FLOAT_LANES];
    vst1q_f32(lanes, lanes_0);
    vst1q_f32(lanes + 4, lanes_4);
    for (; x < width; ++x) {
      const float difference = pa[x] - pb[x];
      lanes[x % FLOAT_LANES] += difference < 0 ? -difference : difference;
    }
    sum += add_float_lanes(lanes);
  }
  return sum;
}

} // namespace

const Kernels kernels_neon = {
  { { block_row_8<SAD>, block_row_8<NOISE_SAD>, block_row_8<NOISY_PIXELS> },
    { block_row_16<SAD>, block_row_16<NOISE_SAD>, block_row_16<NOISY_PIXELS> } },
  { plane_sad_8, plane_sad_16 },
  plane_sad_float
};

} // namespace removedirt

#endif // NEON_INTRINSICS
