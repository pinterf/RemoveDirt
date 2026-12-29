// RemoveDirt: SSE2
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

#include <cstdlib>
#include <emmintrin.h>

namespace removedirt {

namespace {

inline __m128i load(const uint8_t* p) { return _mm_loadu_si128(reinterpret_cast<const __m128i*>(p)); }
inline __m128i load_half(const uint8_t* p) { return _mm_loadl_epi64(reinterpret_cast<const __m128i*>(p)); }

inline __m128i difference_epu8(__m128i a, __m128i b) { return _mm_or_si128(_mm_subs_epu8(a, b), _mm_subs_epu8(b, a)); }
inline __m128i difference_epu16(__m128i a, __m128i b) { return _mm_or_si128(_mm_subs_epu16(a, b), _mm_subs_epu16(b, a)); }

// psadbw makes a sum of each half of the register: that is a line of two blocks
template<BlockMetric METRIC>
void block_row_8(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result) {
  const __m128i zero = _mm_setzero_si128();
  const __m128i noise_8 = _mm_set1_epi8(static_cast<char>(noise));

  const auto two_blocks = [&](int i, auto load_line) {
    const uint8_t* pa = a.ptr + i * BLOCK_SIZE;
    const uint8_t* pb = b.ptr + i * BLOCK_SIZE;
    __m128i sum = zero;
    for (int y = 0; y < BLOCK_SIZE; ++y, pa += a.pitch, pb += b.pitch) {
      const __m128i line_a = load_line(pa), line_b = load_line(pb);
      if constexpr (METRIC == SAD)
        sum = _mm_add_epi32(sum, _mm_sad_epu8(line_a, line_b));
      else {
        const __m128i over = _mm_subs_epu8(difference_epu8(line_a, line_b), noise_8);
        if constexpr (METRIC == NOISE_SAD)
          sum = _mm_add_epi32(sum, _mm_sad_epu8(over, zero));
        else
          sum = _mm_sub_epi8(sum, _mm_cmpeq_epi8(over, zero)); // counts the pixels not over the noise, in 16 columns
      }
    }
    if constexpr (METRIC == NOISY_PIXELS)
      sum = _mm_sub_epi32(_mm_set_epi32(0, 64, 0, 64), _mm_sad_epu8(sum, zero));
    return sum;
  };

  int i = 0;
  for (; i + 2 <= count; i += 2) {
    const __m128i sum = two_blocks(i, load);
    result[i] = _mm_cvtsi128_si32(sum);
    result[i + 1] = _mm_cvtsi128_si32(_mm_unpackhi_epi64(sum, sum));
  }
  if (i < count)
    result[i] = _mm_cvtsi128_si32(two_blocks(i, load_half));
}

// A register is a line of one block
template<BlockMetric METRIC>
void block_row_16(const SrcPlane& a, const SrcPlane& b, int count, int noise, uint32_t* result) {
  const __m128i zero = _mm_setzero_si128();
  const __m128i noise_16 = _mm_set1_epi16(static_cast<short>(noise));

  for (int i = 0; i < count; ++i) {
    const uint8_t* pa = a.ptr + i * BLOCK_SIZE * 2;
    const uint8_t* pb = b.ptr + i * BLOCK_SIZE * 2;
    __m128i sum = zero;
    for (int y = 0; y < BLOCK_SIZE; ++y, pa += a.pitch, pb += b.pitch) {
      __m128i difference = difference_epu16(load(pa), load(pb));
      if constexpr (METRIC != SAD)
        difference = _mm_subs_epu16(difference, noise_16);
      if constexpr (METRIC == NOISY_PIXELS)
        sum = _mm_sub_epi16(sum, _mm_cmpeq_epi16(difference, zero)); // counts the pixels not over the noise
      else
        sum = _mm_add_epi32(sum, _mm_add_epi32(_mm_unpacklo_epi16(difference, zero), _mm_unpackhi_epi16(difference, zero)));
    }
    if constexpr (METRIC == NOISY_PIXELS)
      sum = _mm_madd_epi16(sum, _mm_set1_epi16(1));
    sum = _mm_add_epi32(sum, _mm_unpackhi_epi64(sum, sum));
    sum = _mm_add_epi32(sum, _mm_srli_si128(sum, 4));
    result[i] = METRIC == NOISY_PIXELS ? 64 - _mm_cvtsi128_si32(sum) : _mm_cvtsi128_si32(sum);
  }
}

inline int64_t sum_epi64(__m128i sum) {
  alignas(16) int64_t parts[2]; // _mm_cvtsi128_si64 is missing in 32 bit builds
  _mm_store_si128(reinterpret_cast<__m128i*>(parts), sum);
  return parts[0] + parts[1];
}

int64_t plane_sad_8(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  __m128i sum = _mm_setzero_si128();
  int64_t rest = 0;
  for (int y = 0; y < height; ++y) {
    const uint8_t* const pa = a.ptr + y * a.pitch;
    const uint8_t* const pb = b.ptr + y * b.pitch;
    int x = 0;
    for (; x + 16 <= width; x += 16)
      sum = _mm_add_epi64(sum, _mm_sad_epu8(load(pa + x), load(pb + x)));
    for (; x < width; ++x)
      rest += std::abs(pa[x] - pb[x]);
  }
  return sum_epi64(sum) + rest;
}

int64_t plane_sad_16(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  const __m128i zero = _mm_setzero_si128();
  __m128i sum = zero;
  int64_t rest = 0;
  for (int y = 0; y < height; ++y) {
    const uint8_t* const pa = a.ptr + y * a.pitch;
    const uint8_t* const pb = b.ptr + y * b.pitch;
    __m128i line = zero; // 32 bits are enough for a line
    int x = 0;
    for (; x + 8 <= width; x += 8) {
      const __m128i difference = difference_epu16(load(pa + x * 2), load(pb + x * 2));
      line = _mm_add_epi32(line, _mm_add_epi32(_mm_unpacklo_epi16(difference, zero), _mm_unpackhi_epi16(difference, zero)));
    }
    sum = _mm_add_epi64(sum, _mm_add_epi64(_mm_unpacklo_epi32(line, zero), _mm_unpackhi_epi32(line, zero)));
    for (; x < width; ++x)
      rest += std::abs(reinterpret_cast<const uint16_t*>(pa)[x] - reinterpret_cast<const uint16_t*>(pb)[x]);
  }
  return sum_epi64(sum) + rest;
}

double plane_sad_float(const SrcPlane& a, const SrcPlane& b, int width, int height) {
  const __m128 no_sign = _mm_castsi128_ps(_mm_set1_epi32(0x7FFFFFFF));
  double sum = 0;
  for (int y = 0; y < height; ++y) {
    const float* const pa = reinterpret_cast<const float*>(a.ptr + y * a.pitch);
    const float* const pb = reinterpret_cast<const float*>(b.ptr + y * b.pitch);
    __m128 lanes_0 = _mm_setzero_ps(), lanes_4 = _mm_setzero_ps();
    int x = 0;
    for (; x + FLOAT_LANES <= width; x += FLOAT_LANES) {
      lanes_0 = _mm_add_ps(lanes_0, _mm_and_ps(no_sign, _mm_sub_ps(_mm_loadu_ps(pa + x), _mm_loadu_ps(pb + x))));
      lanes_4 = _mm_add_ps(lanes_4, _mm_and_ps(no_sign, _mm_sub_ps(_mm_loadu_ps(pa + x + 4), _mm_loadu_ps(pb + x + 4))));
    }
    float lanes[FLOAT_LANES];
    _mm_storeu_ps(lanes, lanes_0);
    _mm_storeu_ps(lanes + 4, lanes_4);
    for (; x < width; ++x) {
      const float difference = pa[x] - pb[x];
      lanes[x % FLOAT_LANES] += difference < 0 ? -difference : difference;
    }
    sum += add_float_lanes(lanes);
  }
  return sum;
}

} // namespace

const Kernels kernels_sse2 = {
  { { block_row_8<SAD>, block_row_8<NOISE_SAD>, block_row_8<NOISY_PIXELS> },
    { block_row_16<SAD>, block_row_16<NOISE_SAD>, block_row_16<NOISY_PIXELS> } },
  { plane_sad_8, plane_sad_16 },
  plane_sad_float
};

} // namespace removedirt

#endif // INTEL_INTRINSICS
