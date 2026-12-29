// RemoveDirt: AVX2. This file is compiled for AVX2, nothing else may be here.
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

#ifdef INTEL_INTRINSICS

#include "rd_kernels.h"

#include <immintrin.h>

namespace removedirt {

namespace {

inline __m256i load(const uint8_t* p) { return _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p)); }

inline __m256i difference_epu8(__m256i a, __m256i b) { return _mm256_or_si256(_mm256_subs_epu8(a, b), _mm256_subs_epu8(b, a)); }
inline __m256i difference_epu16(__m256i a, __m256i b) { return _mm256_or_si256(_mm256_subs_epu16(a, b), _mm256_subs_epu16(b, a)); }

inline SrcPlane blocks_from(const SrcPlane& plane, int block, int pixel_size) {
  return { plane.ptr + static_cast<ptrdiff_t>(block) * BLOCK_SIZE * pixel_size, plane.pitch };
}

// Four blocks at once, as in SSE2. The rest is for SSE2
template<BlockMetric METRIC>
void block_row_8(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result) {
  const __m256i zero = _mm256_setzero_si256();
  const __m256i noise_8 = _mm256_set1_epi8(static_cast<char>(noise));
  const __m256i even = _mm256_setr_epi32(0, 2, 4, 6, 0, 2, 4, 6);

  int i = 0;
  for (; i + 4 <= count; i += 4) {
    const uint8_t* pa = a.ptr + i * BLOCK_SIZE;
    const uint8_t* pb = b.ptr + i * BLOCK_SIZE;
    __m256i sum = zero;
    for (int y = 0; y < BLOCK_SIZE; ++y, pa += a.pitch, pb += b.pitch) {
      if constexpr (METRIC == SAD)
        sum = _mm256_add_epi32(sum, _mm256_sad_epu8(load(pa), load(pb)));
      else {
        const __m256i over = _mm256_subs_epu8(difference_epu8(load(pa), load(pb)), noise_8);
        if constexpr (METRIC == NOISE_SAD)
          sum = _mm256_add_epi32(sum, _mm256_sad_epu8(over, zero));
        else
          sum = _mm256_sub_epi8(sum, _mm256_cmpeq_epi8(over, zero)); // counts the pixels not over the noise, in 32 columns
      }
    }
    if constexpr (METRIC == NOISY_PIXELS)
      sum = _mm256_sub_epi32(_mm256_setr_epi32(64, 0, 64, 0, 64, 0, 64, 0), _mm256_sad_epu8(sum, zero));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(result + i), _mm256_castsi256_si128(_mm256_permutevar8x32_epi32(sum, even)));
  }
  if (i < count)
    kernels_sse2.block_row[0][METRIC](blocks_from(a, i, 1), blocks_from(b, i, 1), count - i, noise, result + i);
}

// Two blocks at once, one in each half
template<BlockMetric METRIC>
void block_row_16(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result) {
  const __m256i zero = _mm256_setzero_si256();
  const __m256i noise_16 = _mm256_set1_epi16(static_cast<short>(noise));

  int i = 0;
  for (; i + 2 <= count; i += 2) {
    const uint8_t* pa = a.ptr + i * BLOCK_SIZE * 2;
    const uint8_t* pb = b.ptr + i * BLOCK_SIZE * 2;
    __m256i sum = zero;
    for (int y = 0; y < BLOCK_SIZE; ++y, pa += a.pitch, pb += b.pitch) {
      __m256i difference = difference_epu16(load(pa), load(pb));
      if constexpr (METRIC != SAD)
        difference = _mm256_subs_epu16(difference, noise_16);
      if constexpr (METRIC == NOISY_PIXELS)
        sum = _mm256_sub_epi16(sum, _mm256_cmpeq_epi16(difference, zero)); // counts the pixels not over the noise
      else
        sum = _mm256_add_epi32(sum, _mm256_add_epi32(_mm256_unpacklo_epi16(difference, zero), _mm256_unpackhi_epi16(difference, zero)));
    }
    if constexpr (METRIC == NOISY_PIXELS)
      sum = _mm256_madd_epi16(sum, _mm256_set1_epi16(1));
    __m128i sums = _mm_hadd_epi32(_mm256_castsi256_si128(sum), _mm256_extracti128_si256(sum, 1)); // 2 + 2 parts
    sums = _mm_hadd_epi32(sums, sums);
    if constexpr (METRIC == NOISY_PIXELS)
      sums = _mm_sub_epi32(_mm_set1_epi32(64), sums);
    _mm_storel_epi64(reinterpret_cast<__m128i*>(result + i), sums);
  }
  if (i < count)
    kernels_sse2.block_row[1][METRIC](blocks_from(a, i, 2), blocks_from(b, i, 2), count - i, noise, result + i);
}

inline int64_t sum_epi64(__m256i sum) {
  alignas(32) int64_t parts[4];
  _mm256_store_si256(reinterpret_cast<__m256i*>(parts), sum);
  return parts[0] + parts[1] + parts[2] + parts[3];
}

int64_t plane_sad_8(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  __m256i sum = _mm256_setzero_si256();
  const int width_32 = width & ~31;
  for (int y = 0; y < height; ++y) {
    const uint8_t* const pa = a.ptr + y * a.pitch;
    const uint8_t* const pb = b.ptr + y * b.pitch;
    for (int x = 0; x < width_32; x += 32)
      sum = _mm256_add_epi64(sum, _mm256_sad_epu8(load(pa + x), load(pb + x)));
  }
  const int64_t rest = width_32 == width ? 0 :
    kernels_sse2.plane_sad[0]({ a.ptr + width_32, a.pitch }, { b.ptr + width_32, b.pitch }, width - width_32, height);
  return sum_epi64(sum) + rest;
}

int64_t plane_sad_16(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  const __m256i zero = _mm256_setzero_si256();
  __m256i sum = zero;
  const int width_16 = width & ~15;
  for (int y = 0; y < height; ++y) {
    const uint8_t* const pa = a.ptr + y * a.pitch;
    const uint8_t* const pb = b.ptr + y * b.pitch;
    __m256i line = zero; // 32 bits are enough for a line
    for (int x = 0; x < width_16; x += 16) {
      const __m256i difference = difference_epu16(load(pa + x * 2), load(pb + x * 2));
      line = _mm256_add_epi32(line, _mm256_add_epi32(_mm256_unpacklo_epi16(difference, zero), _mm256_unpackhi_epi16(difference, zero)));
    }
    sum = _mm256_add_epi64(sum, _mm256_add_epi64(_mm256_unpacklo_epi32(line, zero), _mm256_unpackhi_epi32(line, zero)));
  }
  const int64_t rest = width_16 == width ? 0 :
    kernels_sse2.plane_sad[1]({ a.ptr + width_16 * 2, a.pitch }, { b.ptr + width_16 * 2, b.pitch }, width - width_16, height);
  return sum_epi64(sum) + rest;
}

double plane_sad_float(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  const __m256 no_sign = _mm256_castsi256_ps(_mm256_set1_epi32(0x7FFFFFFF));
  double sum = 0;
  for (int y = 0; y < height; ++y) {
    const float* const pa = reinterpret_cast<const float*>(a.ptr + y * a.pitch);
    const float* const pb = reinterpret_cast<const float*>(b.ptr + y * b.pitch);
    __m256 lanes_8 = _mm256_setzero_ps();
    int x = 0;
    for (; x + FLOAT_LANES <= width; x += FLOAT_LANES)
      lanes_8 = _mm256_add_ps(lanes_8, _mm256_and_ps(no_sign, _mm256_sub_ps(_mm256_loadu_ps(pa + x), _mm256_loadu_ps(pb + x))));
    float lanes[FLOAT_LANES];
    _mm256_storeu_ps(lanes, lanes_8);
    for (; x < width; ++x) {
      const float difference = pa[x] - pb[x];
      lanes[x % FLOAT_LANES] += difference < 0 ? -difference : difference;
    }
    sum += add_float_lanes(lanes);
  }
  return sum;
}

} // namespace

const Kernels kernels_avx2 = {
  { { block_row_8<SAD>, block_row_8<NOISE_SAD>, block_row_8<NOISY_PIXELS> },
    { block_row_16<SAD>, block_row_16<NOISE_SAD>, block_row_16<NOISY_PIXELS> } },
  { plane_sad_8, plane_sad_16 },
  plane_sad_float
};

} // namespace removedirt

#endif // INTEL_INTRINSICS
