// RemoveDirt: processor features, for hosts which do not tell them (VapourSynth). AviSynth has its own detection.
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

#include "rd_cpu.h"

#ifdef INTEL_INTRINSICS
#ifdef _MSC_VER
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#endif

namespace removedirt {

#ifdef INTEL_INTRINSICS

namespace {

struct Registers { uint32_t eax, ebx, ecx, edx; };

Registers cpuid(int leaf) {
  Registers r{};
#ifdef _MSC_VER
  int regs[4];
  __cpuidex(regs, leaf, 0);
  r = { (uint32_t)regs[0], (uint32_t)regs[1], (uint32_t)regs[2], (uint32_t)regs[3] };
#else
  __cpuid_count(leaf, 0, r.eax, r.ebx, r.ecx, r.edx);
#endif
  return r;
}

// The register states which the operating system saves
uint32_t xgetbv0() {
#if defined(_MSC_VER) && !defined(__clang__)
  return (uint32_t)_xgetbv(0);
#else // the intrinsic would need -mxsave
  uint32_t eax, edx;
  __asm__ volatile("xgetbv" : "=a"(eax), "=d"(edx) : "c"(0));
  return eax;
#endif
}

constexpr bool has(uint32_t reg, uint32_t mask) { return (reg & mask) == mask; }

} // namespace

CpuFeatures detect_cpu() {
  CpuFeatures cpu{};
  const uint32_t max_leaf = cpuid(0).eax;
  const Registers r1 = cpuid(1);
  cpu.sse2 = has(r1.edx, 1u << 26);

  constexpr uint32_t OSXSAVE_AVX_FMA = 1u << 27 | 1u << 28 | 1u << 12;
  if (max_leaf < 7 || !has(r1.ecx, OSXSAVE_AVX_FMA)) // the AVX2 file is compiled with FMA, too
    return cpu;
  cpu.avx2 = has(xgetbv0(), 0x06) && has(cpuid(7).ebx, 1u << 5); // xmm, ymm
  return cpu;
}

#else

CpuFeatures detect_cpu() {
  CpuFeatures cpu{};
#ifdef NEON_INTRINSICS
  cpu.neon = true; // part of aarch64
#endif
  return cpu;
}

#endif

} // namespace removedirt
