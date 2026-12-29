// RemoveDirt core test: the filters against a simple reference, and the SIMD code against C.
//
// core_test [rounds]
// The random numbers and the hash are the same with every compiler and processor.

#include "rd_core.h"
#include "rd_cpu.h"
#include "rd_kernels.h"

#include <algorithm>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <utility>
#include <vector>

using namespace removedirt;

namespace {

std::mt19937 rng(12345); // its sequence is given by the standard; the distributions are not, so they are not used

// One call per statement or initializer: the order of calls inside an expression is up to the compiler
int random_int(int min, int max) { return min + (int)(rng() % (uint32_t)(max - min + 1)); }
template<size_t N>
int one_of(const int (&values)[N]) { return values[rng() % N]; }

int bad = 0;

// Exactly as large as needed: a sanitizer finds every access outside of it
struct Plane {
  int width, height, bits, sample_size;
  ptrdiff_t pitch;
  std::unique_ptr<uint8_t[]> data;

  Plane(int w, int h, int _bits) : width(w), height(h), bits(_bits), sample_size(bits == 8 ? 1 : bits <= 16 ? 2 : 4),
    pitch((ptrdiff_t)(w + random_int(0, 9)) * sample_size), data(new uint8_t[size()]()) {}
  Plane(const Plane& p) : width(p.width), height(p.height), bits(p.bits), sample_size(p.sample_size), pitch(p.pitch), data(new uint8_t[size()]) {
    memcpy(data.get(), p.data.get(), size());
  }

  size_t size() const { return (size_t)pitch * (height - 1) + (size_t)width * sample_size; }
  uint8_t* address(int x, int y) const { return data.get() + y * pitch + (ptrdiff_t)x * sample_size; }
  SrcPlane src() const { return { data.get(), pitch }; }
  DstPlane dst() const { return { data.get(), pitch }; }

  int at(int x, int y) const { return bits == 8 ? *address(x, y) : *reinterpret_cast<const uint16_t*>(address(x, y)); }
  void set(int x, int y, int v) {
    if (bits == 8)
      *address(x, y) = (uint8_t)v;
    else
      *reinterpret_cast<uint16_t*>(address(x, y)) = (uint16_t)v;
  }
  bool operator==(const Plane& p) const {
    for (int y = 0; y < height; ++y)
      if (memcmp(address(0, y), p.address(0, y), (size_t)width * sample_size))
        return false;
    return true;
  }
};

std::vector<std::pair<const char*, CpuFeatures>> cpu_levels() {
  std::vector<std::pair<const char*, CpuFeatures>> levels = { { "C", {} } };
  const CpuFeatures cpu = detect_cpu();
  if (cpu.sse2)
    levels.push_back({ "SSE2", { true, false, false } });
  if (cpu.avx2)
    levels.push_back({ "AVX2", { true, true, false } });
  if (cpu.neon)
    levels.push_back({ "NEON", { false, false, true } });
  return levels;
}

// ------------------------------------------------------------
// Kernels against C: noise, equal planes and the largest differences
// ------------------------------------------------------------

void test_kernels(int rounds) {
  const auto levels = cpu_levels();
  int compared = 0;
  for (int round = 0; round < rounds; ++round) {
    const int bits = one_of({ 8, 10, 16, 32 });
    const int blocks = random_int(1, 21), height = random_int(1, 20), kind = random_int(0, 3);
    const int width = blocks * 8 + random_int(0, 7);
    Plane a(width, std::max(height, 8), bits), b(width, std::max(height, 8), bits);
    for (int y = 0; y < a.height; ++y)
      for (int x = 0; x < width; ++x) {
        if (bits == 32) {
          const float fa = (float)(random_int(0, 65535) - 9000) / 40000.0f, fb = kind == 1 ? fa : (float)random_int(0, 65535) / 40000.0f;
          memcpy(a.address(x, y), &fa, 4);
          memcpy(b.address(x, y), &fb, 4);
          continue;
        }
        const int max = (1 << bits) - 1, va = kind == 2 ? max : random_int(0, max);
        a.set(x, y, va);
        b.set(x, y, kind == 1 ? va : kind == 2 ? 0 : kind == 3 ? std::clamp(va + random_int(-20, 20), 0, max) : random_int(0, max));
      }
    const int noise = one_of({ 0, 1, 10, 19, 60, 255 }) << (bits <= 16 ? bits - 8 : 0);

    for (const auto& level : levels) {
      ++compared;
      bool ok = plane_difference(a.src(), b.src(), width, height, bits, level.second) == plane_difference(b.src(), a.src(), width, height, bits, {});
      if (bits <= 16)
        for (int metric = 0; metric < BLOCK_METRICS; ++metric) {
          std::vector<uint32_t> expected(blocks), result(blocks + 1, 0x55555555);
          kernels_c.block_row[bits > 8][metric](a.src(), b.src(), blocks, noise, expected.data());
          select_kernels(level.second).block_row[bits > 8][metric](a.src(), b.src(), blocks, noise, result.data());
          ok = ok && std::equal(expected.begin(), expected.end(), result.begin()) && result[blocks] == 0x55555555;
        }
      if (!ok && ++bad <= 10)
        printf("  kernels: %s differs from C, %d bits, %d blocks, height %d, noise %d\n", level.first, bits, blocks, height, noise);
    }
  }
  printf("kernels: %d comparisons\n", compared);
}

// ------------------------------------------------------------
// The reference: written from the description of the filter, slow, on planes padded to whole blocks
// ------------------------------------------------------------

struct Reference {
  int bits, block_w_uv, block_h_uv, blocks_x, blocks_y;
  RestoreParams p;
  int motion = 0, dist = 0, restored = 0;
  enum State { NONE, MOTION, NEIGHBOUR, BOTH, EDGE };
  std::vector<State> state;
  std::vector<char> pending;

  State& at(int x, int y) { return state[(size_t)y * blocks_x + x]; }

  static Plane pad(const Plane& p, int width, int height) {
    Plane result(width, height, p.bits);
    for (int y = 0; y < height; ++y)
      for (int x = 0; x < width; ++x)
        result.set(x, y, p.at(std::min(x, p.width - 1), std::min(y, p.height - 1)));
    return result;
  }

  // between the pixels (x, y) and (x + dx, y + dy), and "count" pixels along the edge
  static int edge(const Plane& p, int x, int y, bool vertical, int count) {
    int sum = 0;
    for (int i = 0; i < count; ++i)
      sum += vertical ? std::abs(p.at(x, y + i) - p.at(x + 1, y + i)) : std::abs(p.at(x + i, y) - p.at(x + i, y + 1));
    return sum;
  }

  bool visible(const std::vector<Plane>& dst, const std::vector<Plane>& src, int bx, int by, int dx, int dy) const {
    const bool vertical = dx != 0;
    int sums[2] = {}; // luma, chroma: dst - src
    for (size_t i = 0; i < dst.size(); ++i) {
      const int w = i ? block_w_uv : 8, h = i ? block_h_uv : 8;
      const int x = bx * w + (dx < 0 ? -1 : dx > 0 ? w - 1 : 0), y = by * h + (dy < 0 ? -1 : dy > 0 ? h - 1 : 0);
      sums[i > 0] += edge(dst[i], x, y, vertical, vertical ? h : w) - edge(src[i], x, y, vertical, vertical ? h : w);
    }
    const int scale = 1 << (bits - 8);
    return sums[0] > p.pthreshold * scale || (dst.size() > 1 && sums[1] > p.cthreshold * scale * (vertical ? block_h_uv : block_w_uv) / 4);
  }

  // dst: the frame to restore. The planes are Y, or Y, U, V
  void run(std::vector<Plane>& dst, const std::vector<Plane>& src, const Plane& before, const Plane& after) {
    for (int by = 0; by < blocks_y; ++by)
      for (int bx = 0; bx < blocks_x; ++bx) {
        int64_t sum = 0;
        int noisy = 0;
        const int noise = p.noise << (bits - 8);
        for (int y = 0; y < 8; ++y)
          for (int x = 0; x < 8; ++x) {
            const int d = std::abs(before.at(bx * 8 + x, by * 8 + y) - after.at(bx * 8 + x, by * 8 + y));
            sum += std::max(d - noise, 0);
            noisy += d > noise;
          }
        const bool is_motion = p.noise > 0 && p.noisy >= 0 ? noisy >= p.noisy : sum >= (int64_t)p.mthreshold << (bits - 8);
        state.push_back(is_motion ? MOTION : NONE);
        motion += is_motion;
      }

    if (p.dist > 0 && !(p.tolerance == 0 && p.dmode == 2)) {
      const std::vector<State> before_marking = state;
      const int64_t window = (int64_t)(2 * p.dist + 1) * (2 * p.dist + 1);
      for (int by = 0; by < blocks_y; ++by)
        for (int bx = 0; bx < blocks_x; ++bx) {
          int count = 0;
          for (int y = std::max(by - p.dist, 0); y <= std::min(by + p.dist, blocks_y - 1); ++y)
            for (int x = std::max(bx - p.dist, 0); x <= std::min(bx + p.dist, blocks_x - 1); ++x)
              count += before_marking[(size_t)y * blocks_x + x] == MOTION;
          State& s = at(bx, by);
          if ((int64_t)count * 100 > window * p.tolerance)
            s = s == MOTION ? BOTH : NEIGHBOUR;
        }
      const int dmode = p.tolerance == 0 ? 0 : p.dmode;
      for (State& s : state) {
        const bool was_motion = s == MOTION || s == BOTH;
        if ((s == MOTION && dmode > 0) || (s == NEIGHBOUR && dmode == 2))
          s = NONE;
        dist += (s != NONE) - was_motion;
      }
    }

    for (const State s : state)
      pending.push_back(s != NONE);
    for (bool again = true; again;) {
      again = false;
      for (int by = 0; by < blocks_y; ++by)
        for (int bx = 0; bx < blocks_x; ++bx) {
          char& is_pending = pending[(size_t)by * blocks_x + bx];
          if (!is_pending)
            continue;
          is_pending = 0;
          for (size_t i = 0; i < dst.size(); ++i) {
            const int w = i ? block_w_uv : 8, h = i ? block_h_uv : 8;
            for (int y = by * h; y < by * h + h; ++y)
              for (int x = bx * w; x < bx * w + w; ++x)
                dst[i].set(x, y, src[i].at(x, y));
          }
          const int neighbours[4][2] = { { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 } };
          for (const auto& d : neighbours) {
            const int x = bx + d[0], y = by + d[1];
            if (x < 0 || y < 0 || x >= blocks_x || y >= blocks_y || at(x, y) != NONE || !visible(dst, src, bx, by, d[0], d[1]))
              continue;
            at(x, y) = EDGE;
            pending[(size_t)y * blocks_x + x] = 1;
            ++restored;
            again = true;
          }
        }
    }
  }
};

uint64_t hash = 14695981039346656037ull;

// Two frames of a film: background, a moving object, noise, and dirt in single blocks
void fill(std::vector<Plane>& planes, int seed, int position, int noise, int dirt, int bits, int sub_w, int sub_h) {
  for (size_t i = 0; i < planes.size(); ++i) {
    Plane& p = planes[i];
    const int unit_w = 8 >> (i ? sub_w : 0), unit_h = 8 >> (i ? sub_h : 0);
    std::vector<char> dirty((size_t)(p.width / unit_w + 1) * (p.height / unit_h + 1));
    for (char& d : dirty)
      d = random_int(1, 100) <= dirt;
    for (int y = 0; y < p.height; ++y)
      for (int x = 0; x < p.width; ++x) {
        const int lx = x * 8 / unit_w, ly = y * 8 / unit_h;
        int v = 50 + (lx * (seed % 5) + ly * (seed % 3)) / 2 % 120;
        if (std::abs(lx - position) < 18 && std::abs(ly - 30) < 14)
          v = 220 - lx % 20;
        if (dirty[(size_t)(y / unit_h) * (p.width / unit_w + 1) + x / unit_w] && x % unit_w && y % unit_h)
          v = 245;
        v = (v << (bits - 8)) + (noise ? random_int(-noise * (1 << (bits - 8)), noise * (1 << (bits - 8))) : 0);
        p.set(x, y, std::clamp(v, 0, (1 << bits) - 1));
      }
  }
}

void test_restore(int rounds) {
  const auto levels = cpu_levels();
  int compared = 0, changed = 0;
  int64_t kinds[3] = {};
  for (int round = 0; round < rounds; ++round) {
    const int bits = one_of({ 8, 8, 10, 12, 16 });
    const int format = random_int(0, 3); // Y or grey, 4:2:0, 4:2:2, 4:4:4
    const int sub_w = format == 1 || format == 2, sub_h = format == 1;
    const int width = random_int(1, 90) << sub_w, height = random_int(1, 60) << sub_h;
    RestoreParams p;
    p.mthreshold = one_of({ 0, 40, 160, 160, 400, 3000 });
    p.noise = one_of({ 0, 0, 5, 10, 60 });
    p.noisy = one_of({ -1, 0, 4, 12, 30, 65 });
    p.dist = one_of({ 0, 1, 1, 2, 3, 9, 200 });
    p.tolerance = one_of({ 0, 2, 12, 12, 40, 100 });
    p.dmode = random_int(0, 2);
    p.pthreshold = one_of({ -9, 0, 4, 10, 60, 5000 });
    p.cthreshold = one_of({ -9, 0, 4, 10, 60, 5000 });

    const auto frame = [&] {
      std::vector<Plane> planes;
      planes.emplace_back(width, height, bits);
      for (int i = 1; i < (format ? 3 : 1); ++i)
        planes.emplace_back(width >> sub_w, height >> sub_h, bits);
      return planes;
    };
    const int seed = random_int(0, 99), position = random_int(0, 60), step = random_int(0, 6), noise = one_of({ 0, 2, 5 });
    std::vector<Plane> before = frame(), after = frame(), src = frame(), clip = frame();
    fill(before, seed, position - step, noise, 0, bits, sub_w, sub_h);
    fill(after, seed, position + step, noise, 0, bits, sub_w, sub_h);
    fill(src, seed, position, noise, one_of({ 0, 3, 20 }), bits, sub_w, sub_h);
    fill(clip, seed, position + random_int(-4, 4), noise, 0, bits, sub_w, sub_h);

    const int blocks_x = (width + 7) / 8, blocks_y = (height + 7) / 8;
    Reference reference{ bits, 8 >> sub_w, 8 >> sub_h, blocks_x, blocks_y, p, 0, 0, 0, {}, {} };
    const auto padded = [&](const std::vector<Plane>& planes) {
      std::vector<Plane> result;
      for (size_t i = 0; i < planes.size(); ++i)
        result.push_back(Reference::pad(planes[i], blocks_x * 8 >> (i ? sub_w : 0), blocks_y * 8 >> (i ? sub_h : 0)));
      return result;
    };
    std::vector<Plane> expected = padded(clip);
    reference.run(expected, padded(src), padded(before)[0], padded(after)[0]);
    kinds[0] += reference.motion;
    kinds[1] += std::abs(reference.dist);
    kinds[2] += reference.restored;

    bool was_changed = false;
    for (const auto& level : levels) {
      const BlockRestorer restorer({ width, height, bits, format != 0, sub_w, sub_h }, p, level.second);
      BlockRestorer::State state(restorer);
      std::vector<Plane> result(clip);
      SrcFrame s{};
      DstFrame d{};
      for (size_t i = 0; i < result.size(); ++i) {
        s[i] = src[i].src();
        d[i] = result[i].dst();
      }
      restorer.detect(state, before[0].src(), after[0].src());
      restorer.restore(state, d, s);

      ++compared;
      bool ok = state.motion_blocks == reference.motion && state.dist_blocks == reference.dist && state.restored_blocks == reference.restored;
      for (size_t i = 0; i < result.size(); ++i) {
        for (int y = 0; y < result[i].height; ++y)
          for (int x = 0; x < result[i].width; ++x) {
            ok = ok && result[i].at(x, y) == expected[i].at(x, y);
            if (&level == &levels[0])
              hash = (hash ^ (uint32_t)result[i].at(x, y)) * 1099511628211ull;
          }
        was_changed = was_changed || !(result[i] == clip[i]);
      }
      if (!ok && ++bad <= 10)
        printf("  RestoreMotionBlocks %s: %dx%d, %d bits, format %d, mthreshold %d, noise %d, noisy %d, dist %d, tolerance %d, dmode %d, "
          "pthreshold %d, cthreshold %d: blocks %d %d %d, reference %d %d %d\n", level.first, width, height, bits, format, p.mthreshold,
          p.noise, p.noisy, p.dist, p.tolerance, p.dmode, p.pthreshold, p.cthreshold, state.motion_blocks, state.dist_blocks,
          state.restored_blocks, reference.motion, reference.dist, reference.restored);
    }
    changed += was_changed;
  }
  printf("RestoreMotionBlocks: %d comparisons with the reference, %d of %d frames changed\n", compared, changed, rounds);
  printf("blocks: %" PRId64 " motion, %" PRId64 " dist, %" PRId64 " restored\n", kinds[0], kinds[1], kinds[2]);
  printf("hash of the output, %d rounds: %016" PRIx64 "\n", rounds, hash);
}

} // namespace

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IONBF, 0); // everything is visible if it crashes
  const int rounds = argc > 1 ? atoi(argv[1]) : 3000;
  printf("levels:");
  for (const auto& level : cpu_levels())
    printf(" %s", level.first);
  printf("\n");
  test_kernels(rounds);
  test_restore(rounds);
  printf(bad ? "FAILED (%d)\n" : "OK\n", bad);
  return bad ? 1 : 0;
}
