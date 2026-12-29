// RemoveDirt plugin test: the built plugin in a real AviSynth+ and in a real VapourSynth, on any platform.
//
//   plugin_test <plugin file, full path> [rounds]
//
// The program is a small host of both. It loads AviSynth+ and VapourSynth (R55 or newer, API 4) at run time, one of them is
// enough. Classic AviSynth 2.6 can be used, too, with its 8 bit formats. The clips of the program go through the filters with
// random formats, sizes, clips and parameters. Checked:
// - every plane of every frame is what the core makes from the right frames of the right clips (core_test checks the core)
// - the same with many threads: Prefetch(4) in AviSynth+, all frames at once in VapourSynth
// - VapourSynth: the frame properties, no message about frames or nodes which were not released, and no frame of
//   the scene clips of SCSelect and of the alternative clip is made in vain
// - wrong parameters end in an error message
// Exit code: 0 if everything is right.
//
// Only C interfaces are used: any compiler can be used, whatever AviSynth+ and VapourSynth were built with.

#define NOMINMAX
#include <avisynth_c_loader.hpp>
#include <vapoursynth/VapourSynth4.h>

#include "rd_core.h"
#include "rd_cpu.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <dlfcn.h>
#endif

namespace {

avsc::Library avs;
AVS_ScriptEnvironment* env = nullptr;
const VSAPI* vsapi = nullptr;
VSCore* core = nullptr;

std::mt19937 rng(4711);
int random_int(int min, int max) { return min + (int)(rng() % (uint32_t)(max - min + 1)); }
template<size_t N>
int one_of(const int (&values)[N]) { return values[rng() % N]; }

int bad = 0;
void report(const std::string& what, const std::string& call) {
  if (++bad <= 10)
    printf("  %s: %s\n", what.c_str(), call.c_str());
}

// ------------------------------------------------------------
// Test clips
// ------------------------------------------------------------

struct Format {
  const char* name; // AviSynth
  VSColorFamily family;
  int bits, sub_w, sub_h;
  bool alpha = false; // only in AviSynth
};

// The first ones are for RestoreMotionBlocks
const Format formats[] = {
  { "Y8", cfGray, 8, 0, 0 }, { "YV12", cfYUV, 8, 1, 1 }, { "YV16", cfYUV, 8, 1, 0 }, { "YV24", cfYUV, 8, 0, 0 },
  { "YUVA420P8", cfYUV, 8, 1, 1, true }, { "Y10", cfGray, 10, 0, 0 }, { "YUV420P10", cfYUV, 10, 1, 1 },
  { "YUV422P12", cfYUV, 12, 1, 0 }, { "YUV444P14", cfYUV, 14, 0, 0 }, { "YUV420P16", cfYUV, 16, 1, 1 },
  { "RGBP8", cfRGB, 8, 0, 0 }, { "RGBP16", cfRGB, 16, 0, 0 }, { "Y32", cfGray, 32, 0, 0 }, { "YUV420PS", cfYUV, 32, 1, 1 },
  { "RGBPS", cfRGB, 32, 0, 0 },
};
constexpr int RESTORE_FORMATS = 10;

struct Source {
  Format format;
  int width, height, frames;
  uint32_t seed;
  int dirt;               // % of the blocks
  std::vector<int> scene; // of each frame: another scene has another background

  int planes() const { return format.family == cfGray ? 1 : 3; }
  int bytes() const { return format.bits == 8 ? 1 : format.bits <= 16 ? 2 : 4; }
  int plane_width(int i) const { return i == 1 || i == 2 ? width >> format.sub_w : width; }
  int plane_height(int i) const { return i == 1 || i == 2 ? height >> format.sub_h : height; }
};

// plane: 0, 1, 2 = Y, U, V or R, G, B, 3: alpha. Background, a moving object, noise, dirt
void fill(const Source& s, int n, int plane, uint8_t* row, ptrdiff_t pitch) {
  std::mt19937 noise(s.seed * 1000 + (uint32_t)n * 10 + (uint32_t)plane);
  const bool uv = plane == 1 || plane == 2;
  const int unit_w = 8 >> (uv ? s.format.sub_w : 0), unit_h = 8 >> (uv ? s.format.sub_h : 0);
  const int scene = s.scene[n];
  for (int y = 0; y < s.plane_height(plane); ++y, row += pitch)
    for (int x = 0; x < s.plane_width(plane); ++x) {
      const int lx = x * 8 / unit_w, ly = y * 8 / unit_h;
      int v = 40 + (lx * (1 + scene % 3) + ly * (scene % 5)) / 2 % 100 + scene * 37 % 60;
      if (std::abs(lx - 20 - 5 * n) < 14 && std::abs(ly - 24) < 12)
        v = 230 - lx % 16;
      if ((x / unit_w * 73 + y / unit_h * 151 + n * 197 + (int)s.seed * 31) % 100 < s.dirt && x % unit_w && y % unit_h)
        v = 250;
      v = std::clamp(v * 256 + (int)(noise() % 1200) - 600, 0, 65535);
      if (s.bytes() == 1)
        row[x] = (uint8_t)(v >> 8);
      else if (s.bytes() == 2)
        reinterpret_cast<uint16_t*>(row)[x] = (uint16_t)(v >> (16 - s.format.bits));
      else
        reinterpret_cast<float*>(row)[x] = (float)v / 65535.0f;
    }
}

// The planes of a frame without gaps
struct Picture {
  std::vector<std::vector<uint8_t>> planes;
  std::vector<ptrdiff_t> pitches;

  Picture() = default;
  Picture(const Source& s, int n) {
    for (int i = 0; i < (s.format.alpha ? 4 : s.planes()); ++i) {
      pitches.push_back((ptrdiff_t)s.plane_width(i) * s.bytes());
      planes.emplace_back((size_t)pitches[i] * s.plane_height(i));
      fill(s, n, i, planes[i].data(), pitches[i]);
    }
  }
  removedirt::SrcFrame src() const {
    removedirt::SrcFrame frame{};
    for (size_t i = 0; i < std::min<size_t>(planes.size(), 3); ++i)
      frame[i] = { planes[i].data(), pitches[i] };
    return frame;
  }
  removedirt::DstFrame dst() {
    removedirt::DstFrame frame{};
    for (size_t i = 0; i < std::min<size_t>(planes.size(), 3); ++i)
      frame[i] = { planes[i].data(), pitches[i] };
    return frame;
  }
  bool plane_equals(size_t i, const uint8_t* row, ptrdiff_t pitch) const {
    for (size_t offset = 0; offset < planes[i].size(); offset += pitches[i], row += pitch)
      if (memcmp(&planes[i][offset], row, pitches[i]))
        return false;
    return true;
  }
};

// ------------------------------------------------------------
// A random call, and the frames which it should have
// ------------------------------------------------------------

struct Expected {
  Picture picture;
  int origin; // the clip whose frame properties the output frame has
  bool returned; // the unchanged frame of that clip
};

struct Call {
  bool select; // SCSelect, or RestoreMotionBlocks
  std::vector<const char*> names; // of the clips
  std::vector<std::optional<Source>> clips;
  std::vector<std::pair<std::string, double>> values;
  std::vector<std::string> bools; // the names of the ones in values which are bool in AviSynth
  int frames;

  const char* filter() const { return select ? "SCSelect" : "RestoreMotionBlocks"; }
  int value(const char* name, int default_value) const {
    for (const auto& v : values)
      if (v.first == name)
        return (int)v.second;
    return default_value;
  }
  std::string script() const {
    std::string text = std::string(filter()) + "(";
    for (size_t i = 0; i < clips.size(); ++i)
      if (clips[i])
        text += (i ? ", " : "") + std::string(!select && i >= 2 ? std::string(names[i]) + "=" : "") + "c" + std::to_string(i);
    for (const auto& v : values) {
      const bool is_bool = std::find(bools.begin(), bools.end(), v.first) != bools.end();
      std::string number = v.first == "dfactor" ? std::to_string(v.second) : std::to_string((int)v.second);
      text += ", " + v.first + "=" + (is_bool ? v.second != 0 ? "true" : "false" : number);
    }
    return text + ")";
  }
  std::string text() const {
    const Source& s = *clips[0];
    return std::string(s.format.name) + " " + std::to_string(s.width) + "x" + std::to_string(s.height) + " " + script();
  }

  Expected unchanged(int clip, int n) const { return { Picture(*clips[clip], n), clip, true }; }

  Expected expected(int n) const { return select ? expected_select(n) : expected_restore(n); }

  Expected expected_restore(int n) const {
    const Source& s = *clips[0];
    const int alternative = clips[4] ? 4 : 1;
    const bool two = clips[2] && clips[3];
    const int before = two ? 3 : clips[2] ? 2 : 1, after = clips[2] ? 2 : 1, offset = two ? 0 : 1;
    if (n - offset < 0 || n + offset >= frames)
      return unchanged(alternative, n);

    const bool chroma = s.planes() == 3;
    removedirt::RestoreParams p;
    p.mthreshold = value("mthreshold", 160);
    p.noise = value("noise", 0);
    p.noisy = value("noisy", -1);
    p.dist = value("dist", 1);
    p.tolerance = value("tolerance", 12);
    p.dmode = value("dmode", 0);
    p.pthreshold = value("pthreshold", 10);
    p.cthreshold = value("cthreshold", p.pthreshold);
    const removedirt::BlockRestorer restorer({ s.width, s.height, s.format.bits, chroma && !value("grey", 0), s.format.sub_w, s.format.sub_h },
      p, removedirt::CpuFeatures{});
    removedirt::BlockRestorer::State state(restorer);
    Expected result = { Picture(s, n), 0, false };
    restorer.detect(state, Picture(*clips[before], n - offset).src()[0], Picture(*clips[after], n + offset).src()[0]);
    restorer.restore(state, result.picture.dst(), Picture(*clips[1], n).src());
    if (state.total() * 100 > value("gmthreshold", 80) * restorer.block_count())
      return unchanged(alternative, n);
    if (chroma && value("show", 0))
      restorer.show(state, result.picture.dst());
    return result;
  }

  double difference(int n) const { // n, n + 1
    const Source& s = *clips[0];
    const Picture a(s, n), b(s, n + 1);
    int64_t sum = 0;
    for (int i = 0; i < (s.format.family == cfRGB ? 3 : 1); ++i)
      sum += removedirt::plane_difference(a.src()[i], b.src()[i], s.width, s.height, s.format.bits, removedirt::CpuFeatures{});
    return (double)sum;
  }
  Expected expected_select(int n) const {
    enum { BEGIN = 1, END, MOTION };
    if (n == 0)
      return unchanged(BEGIN, n);
    if (n == frames - 1)
      return unchanged(END, n);
    double factor = 4.0;
    for (const auto& v : values)
      if (v.first == "dfactor")
        factor = v.second;
    const double previous = difference(n - 1), next = difference(n);
    return unchanged(factor * previous < next ? END : factor * next < previous ? BEGIN : MOTION, n);
  }
};

Call random_call() {
  Call call;
  call.select = random_int(0, 3) == 0;
  const Format& format = formats[random_int(0, call.select ? (int)std::size(formats) - 1 : RESTORE_FORMATS - 1)];
  Source s{ format, random_int(2, 80) << format.sub_w, random_int(2, 60) << format.sub_h, random_int(1, 9), (uint32_t)(rng() % 1000), 0, {} };
  int scene = 0;
  for (int n = 0; n < s.frames; ++n)
    s.scene.push_back(random_int(0, 3) == 0 ? ++scene : scene);

  // the same film with other noise, and with dirt in some of the clips. One of them can be shorter
  call.names = call.select ? std::vector<const char*>{ "clip", "sbegin", "send", "gmotion" }
    : std::vector<const char*>{ "clip", "restore", "neighbour", "neighbour2", "alternative" };
  call.frames = s.frames;
  for (size_t i = 0; i < call.names.size(); ++i) {
    Source clip = s;
    clip.seed += (uint32_t)i * 1000;
    clip.dirt = one_of({ 0, 0, 4 });
    if (random_int(0, 9) == 0 && s.frames > 1)
      --clip.frames;
    if (!call.select && i >= 2 && random_int(0, 1))
      call.clips.emplace_back();
    else {
      call.frames = std::min(call.frames, clip.frames);
      call.clips.emplace_back(clip);
    }
  }

  const auto add = [&](const char* name, int value) {
    if (random_int(0, 1))
      call.values.emplace_back(name, value);
  };
  call.bools = { "show", "debug", "grey", "planar" };
  if (call.select) {
    if (random_int(0, 1))
      call.values.emplace_back("dfactor", random_int(4, 24) / 4.0);
    return call;
  }
  add("gmthreshold", one_of({ 5, 30, 60, 100 }));
  add("mthreshold", one_of({ 0, 100, 400, 2000 }));
  add("noise", one_of({ 0, 5, 12 }));
  add("noisy", one_of({ -1, 4, 12, 40 }));
  add("dist", one_of({ 0, 1, 2, 5, 60 }));
  add("tolerance", one_of({ 0, 5, 20, 100 }));
  add("dmode", random_int(0, 2));
  add("pthreshold", one_of({ 0, 5, 20, 200 }));
  add("cthreshold", one_of({ 0, 5, 20, 200 }));
  if (random_int(0, 3) == 0)
    call.values.emplace_back("grey", random_int(0, 1));
  if (random_int(0, 3) == 0)
    call.values.emplace_back("show", random_int(0, 1));
  return call;
}

// ------------------------------------------------------------
// AviSynth
// ------------------------------------------------------------

int avs_plane(const Source& s, int i) {
  static const int yuv[] = { AVS_PLANAR_Y, AVS_PLANAR_U, AVS_PLANAR_V, AVS_PLANAR_A }, rgb[] = { AVS_PLANAR_R, AVS_PLANAR_G, AVS_PLANAR_B, AVS_PLANAR_A };
  return (s.format.family == cfRGB ? rgb : yuv)[i];
}

AVS_VideoFrame* AVSC_CC avs_source_frame(AVS_FilterInfo* fi, int n) {
  const Source& s = *static_cast<const Source*>(fi->user_data);
  AVS_VideoFrame* frame = avs.avs_new_video_frame(fi->env, &fi->vi);
  for (int i = 0; i < (s.format.alpha ? 4 : s.planes()); ++i)
    fill(s, std::clamp(n, 0, s.frames - 1), i, avs.avs_get_write_ptr_p(frame, avs_plane(s, i)), avs.avs_get_pitch_p(frame, avs_plane(s, i)));
  return frame;
}
void AVSC_CC avs_source_free(AVS_FilterInfo* fi) { delete static_cast<Source*>(fi->user_data); }
int AVSC_CC avs_source_hints(AVS_FilterInfo*, int hint, int) { return hint == AVS_CACHE_GET_MTMODE ? AVS_MT_NICE_FILTER : 0; }

AVS_Value avs_eval(const std::string& script) {
  return avs.avs_invoke(env, "Eval", avs_new_value_string(avs.avs_save_string(env, script.c_str(), -1)), nullptr);
}

bool avs_supports(const Format& format) {
  AVS_Value value = avs_eval(std::string("BlankClip(length=1, width=64, height=64, pixel_type=\"") + format.name + "\")");
  const bool clip = avs.avs_val_is_clip(value);
  avs.avs_release_value(value);
  return clip;
}

void avs_set_source(const std::string& name, const Source& s) {
  AVS_Value blank = avs_eval("BlankClip(length=" + std::to_string(s.frames) + ", width=" + std::to_string(s.width) + ", height=" +
    std::to_string(s.height) + ", pixel_type=\"" + s.format.name + "\")");
  AVS_FilterInfo* fi = nullptr;
  AVS_Clip* clip = avs.avs_new_c_filter(env, &fi, blank, 1);
  fi->get_frame = avs_source_frame;
  fi->free_filter = avs_source_free;
  fi->set_cache_hints = avs_source_hints;
  fi->user_data = new Source(s);
  AVS_Value value = avs.avs_new_value_clip(clip);
  avs.avs_set_var(env, avs.avs_save_string(env, name.c_str(), -1), value);
  avs.avs_release_value(value);
  avs.avs_release_clip(clip);
  avs.avs_release_value(blank);
}

int test_avisynth(const Call& call, const std::vector<Expected>& expected, bool threads) {
  for (size_t i = 0; i < call.clips.size(); ++i)
    if (call.clips[i])
      avs_set_source("c" + std::to_string(i), *call.clips[i]);
  AVS_Value value = avs_eval(call.script() + (threads ? ".Prefetch(4)" : ""));
  if (!avs.avs_val_is_clip(value)) {
    report(std::string("AviSynth error ") + (avs.avs_val_is_error(value) ? avs.avs_get_as_error(value) : ""), call.text());
    return 0;
  }
  AVS_Clip* clip = avs.avs_take_clip(value, env);
  if (avs.avs_get_video_info(clip)->num_frames != call.frames)
    report("AviSynth: wrong number of frames", call.text());
  const Source& s = *call.clips[0];
  for (int n = 0; n < call.frames; ++n) {
    AVS_VideoFrame* frame = avs.avs_get_frame(clip, n);
    if (const char* error = avs.avs_clip_get_error(clip))
      report(std::string("AviSynth: ") + error, call.text());
    if (!frame)
      break;
    for (size_t i = 0; i < expected[n].picture.planes.size(); ++i)
      if (!expected[n].picture.plane_equals(i, avs.avs_get_read_ptr_p(frame, avs_plane(s, (int)i)), avs.avs_get_pitch_p(frame, avs_plane(s, (int)i))))
        report(std::string("AviSynth") + (threads ? ", Prefetch" : "") + ": frame " + std::to_string(n) + " plane " + std::to_string(i), call.text());
    avs.avs_release_video_frame(frame);
  }
  avs.avs_release_clip(clip);
  avs.avs_release_value(value);
  return call.frames;
}

// ------------------------------------------------------------
// VapourSynth
// ------------------------------------------------------------

struct VsSource {
  Source source;
  VSVideoInfo vi;
  std::atomic<int>* made; // the number of frames
};

const VSFrame* VS_CC vs_source_frame(int n, int activation, void* data, void**, VSFrameContext*, VSCore* c, const VSAPI* api) {
  if (activation != arInitial)
    return nullptr;
  const VsSource& v = *static_cast<const VsSource*>(data);
  VSFrame* frame = api->newVideoFrame(&v.vi.format, v.vi.width, v.vi.height, nullptr, c);
  for (int i = 0; i < v.source.planes(); ++i)
    fill(v.source, n, i, api->getWritePtr(frame, i), api->getStride(frame, i));
  api->mapSetInt(api->getFramePropertiesRW(frame), "_Test", v.source.seed * 100 + n, maReplace);
  if (v.made)
    ++*v.made;
  return frame;
}
void VS_CC vs_source_free(void* data, VSCore*, const VSAPI*) { delete static_cast<VsSource*>(data); }

VSNode* vs_source(const Source& s, std::atomic<int>* made = nullptr) {
  auto* v = new VsSource{ s, {}, made };
  vsapi->queryVideoFormat(&v->vi.format, s.format.family, s.format.bits == 32 ? stFloat : stInteger, s.format.bits, s.format.sub_w, s.format.sub_h, core);
  v->vi.fpsNum = 25;
  v->vi.fpsDen = 1;
  v->vi.width = s.width;
  v->vi.height = s.height;
  v->vi.numFrames = s.frames;
  return vsapi->createVideoFilter2("Test", &v->vi, vs_source_frame, vs_source_free, fmParallel, nullptr, 0, v, core);
}

// The filter, or nullptr and the error text
VSNode* vs_call(const Call& call, const std::vector<VSNode*>& nodes, std::string& error) {
  VSMap* args = vsapi->createMap();
  for (size_t i = 0; i < nodes.size(); ++i)
    if (nodes[i])
      vsapi->mapSetNode(args, call.names[i], nodes[i], maReplace);
  for (const auto& value : call.values)
    if (value.first == "dfactor")
      vsapi->mapSetFloat(args, value.first.c_str(), value.second, maReplace);
    else
      vsapi->mapSetInt(args, value.first.c_str(), (int)value.second, maReplace);
  VSMap* result = vsapi->invoke(vsapi->getPluginByNamespace("removedirt", core), call.filter(), args);
  vsapi->freeMap(args);
  const char* text = vsapi->mapGetError(result);
  error = text ? text : "";
  VSNode* node = text ? nullptr : vsapi->mapGetNode(result, "clip", 0, nullptr);
  vsapi->freeMap(result);
  return node;
}

// All frames of a clip, requested at the same time: the filter runs in many threads
struct AllFrames {
  std::vector<const VSFrame*> frames;
  std::string error;
  int missing;
  std::mutex mutex;
  std::condition_variable done;

  explicit AllFrames(VSNode* node) : frames(vsapi->getVideoInfo(node)->numFrames), missing((int)frames.size()) {
    for (int n = 0; n < (int)frames.size(); ++n)
      vsapi->getFrameAsync(n, node, finished, this);
    std::unique_lock<std::mutex> lock(mutex);
    done.wait(lock, [this] { return missing == 0; });
  }
  ~AllFrames() {
    for (const VSFrame* frame : frames)
      vsapi->freeFrame(frame);
  }

  static void VS_CC finished(void* data, const VSFrame* frame, int n, VSNode*, const char* message) {
    AllFrames& all = *static_cast<AllFrames*>(data);
    const std::lock_guard<std::mutex> lock(all.mutex);
    all.frames[n] = frame;
    if (!frame)
      all.error = message ? message : "";
    if (--all.missing == 0)
      all.done.notify_one();
  }
};

int test_vapoursynth(const Call& call, const std::vector<Expected>& expected) {
  std::vector<std::atomic<int>> made(call.clips.size());
  std::vector<VSNode*> nodes;
  for (size_t i = 0; i < call.clips.size(); ++i)
    nodes.push_back(call.clips[i] ? vs_source(*call.clips[i], &made[i]) : nullptr);
  std::string error;
  VSNode* node = vs_call(call, nodes, error);
  if (!node)
    report("VapourSynth error " + error, call.text());
  else {
    if (vsapi->getVideoInfo(node)->numFrames != call.frames)
      report("VapourSynth: wrong number of frames", call.text());
    const AllFrames all(node);
    if (!all.error.empty())
      report("VapourSynth: " + all.error, call.text());
    std::vector<int> needed(call.clips.size());
    for (int n = 0; n < (int)all.frames.size(); ++n) {
      const VSFrame* frame = all.frames[n];
      needed[expected[n].origin] += expected[n].returned;
      if (!frame)
        continue;
      for (int i = 0; i < call.clips[0]->planes(); ++i)
        if (!expected[n].picture.plane_equals(i, vsapi->getReadPtr(frame, i), vsapi->getStride(frame, i)))
          report("VapourSynth: frame " + std::to_string(n) + " plane " + std::to_string(i), call.text());
      if (vsapi->mapGetInt(vsapi->getFramePropertiesRO(frame), "_Test", 0, nullptr) != (int64_t)call.clips[expected[n].origin]->seed * 100 + n)
        report("VapourSynth: wrong frame properties", call.text());
    }
    for (size_t i = call.select ? 1 : 4; i < needed.size(); ++i)
      if (made[i] != needed[i])
        report("VapourSynth: " + std::to_string(made[i]) + " frames made of '" + call.names[i] + "', " + std::to_string(needed[i]) + " needed", call.text());
    vsapi->freeNode(node);
  }
  for (VSNode* n : nodes)
    vsapi->freeNode(n);
  return call.frames;
}

// ------------------------------------------------------------

void test_filters(int rounds) {
  bool avs_formats[std::size(formats)] = {};
  for (size_t i = 0; i < std::size(formats); ++i)
    avs_formats[i] = env && avs_supports(formats[i]);
  const bool prefetch = env && avs.avs_function_exists(env, "Prefetch");
  int avs_frames = 0, prefetch_frames = 0, vs_frames = 0, calls[2] = {}, returned[2] = {}, processed = 0;
  for (int round = 0; round < rounds; ++round) {
    const Call call = random_call();
    ++calls[call.select];
    std::vector<Expected> expected;
    for (int n = 0; n < call.frames; ++n) {
      expected.push_back(call.expected(n));
      returned[call.select] += expected.back().returned;
      processed += !expected.back().returned;
    }
    const auto format = std::find_if(std::begin(formats), std::end(formats), [&](const Format& f) { return f.name == call.clips[0]->format.name; });
    if (avs_formats[format - std::begin(formats)]) {
      avs_frames += test_avisynth(call, expected, false);
      if (prefetch && round % 4 == 0)
        prefetch_frames += test_avisynth(call, expected, true);
    }
    if (core && !call.clips[0]->format.alpha)
      vs_frames += test_vapoursynth(call, expected);
  }
  printf("RestoreMotionBlocks: %d calls, %d frames processed, %d replaced by the alternative clip\n", calls[0], processed, returned[0]);
  printf("SCSelect: %d calls, %d frames\n", calls[1], returned[1]);
  printf("frames compared: AviSynth %d, with Prefetch(4) %d, VapourSynth %d\n", avs_frames, prefetch_frames, vs_frames);
}

void test_errors() {
  const auto source = [](const Format& format, int width) { return Source{ format, width, 48, 3, 1, 0, { 0, 0, 0 } }; };
  const Format gray = formats[0], yuv440 = { "YUV440P8", cfYUV, 8, 0, 1 }, yuv410 = { "YUV410P8", cfYUV, 8, 2, 2 };
  const Format yuv411 = { "YV411", cfYUV, 8, 2, 0 }, rgb = formats[10], y32 = formats[12];
  const Source a = source(gray, 64), wide = source(gray, 72);
  const std::vector<const char*> restore = { "clip", "restore", "neighbour", "neighbour2", "alternative" }, select = { "clip", "sbegin", "send", "gmotion" };
  using Clips = std::vector<std::optional<Source>>;
  const std::nullopt_t none = std::nullopt;
  const Call calls[] = {
    { false, restore, Clips{ a, wide, none, none, none }, {}, {}, 0 }, { false, restore, Clips{ a, a, wide, none, none }, {}, {}, 0 },
    { false, restore, Clips{ a, a, a, wide, none }, {}, {}, 0 }, { false, restore, Clips{ a, a, none, none, wide }, {}, {}, 0 },
    { false, restore, Clips{ a, a, none, none, none }, { { "dist", -1 } }, {}, 0 },
    { false, restore, Clips{ source(yuv440, 64), source(yuv440, 64), none, none, none }, {}, {}, 0 },
    { false, restore, Clips{ source(yuv410, 64), source(yuv410, 64), none, none, none }, {}, {}, 0 },
    { false, restore, Clips{ source(yuv411, 64), source(yuv411, 64), none, none, none }, {}, {}, 0 },
    { false, restore, Clips{ source(rgb, 64), source(rgb, 64), none, none, none }, {}, {}, 0 },
    { false, restore, Clips{ source(y32, 64), source(y32, 64), none, none, none }, {}, {}, 0 },
    { true, select, Clips{ a, wide, a, a }, {}, {}, 0 }, { true, select, Clips{ a, a, a, source(formats[1], 64) }, {}, {}, 0 },
  };
  int caught = 0, tested = 0;
  for (const Call& call : calls) {
    if (env && avs_supports(call.clips[0]->format)) {
      ++tested;
      for (size_t i = 0; i < call.clips.size(); ++i)
        if (call.clips[i])
          avs_set_source("c" + std::to_string(i), *call.clips[i]);
      AVS_Value value = avs_eval(call.script());
      if (avs.avs_val_is_error(value) && strstr(avs.avs_get_as_error(value), call.filter())) {
        ++caught;
        printf("  %.*s\n", (int)strcspn(avs.avs_get_as_error(value), "\r\n"), avs.avs_get_as_error(value));
      }
      else
        report("AviSynth: no error", call.text());
      avs.avs_release_value(value);
    }
    if (core) {
      ++tested;
      std::vector<VSNode*> nodes;
      for (const auto& clip : call.clips)
        nodes.push_back(clip ? vs_source(*clip) : nullptr);
      std::string error;
      VSNode* node = vs_call(call, nodes, error);
      if (node || error.find(call.filter()) == std::string::npos)
        report("VapourSynth: no error", call.text());
      else
        ++caught;
      vsapi->freeNode(node);
      for (VSNode* n : nodes)
        vsapi->freeNode(n);
    }
  }
  printf("%d of %d errors caught\n", caught, tested);
}

void VS_CC vs_message(int type, const char* text, void*) {
  if (type >= mtWarning)
    report("VapourSynth message", text);
}

VSGetVapourSynthAPI load_vapoursynth() {
#ifdef _WIN32
  // on the PATH. The Python package of the newer versions has another name (seen in R83)
  HMODULE library = LoadLibraryA("libvapoursynth.dll");
  if (!library)
    library = LoadLibraryA("VapourSynth.dll");
  if (!library)
    return nullptr;
  FARPROC address = GetProcAddress(library, "getVapourSynthAPI");
  if (!address)
    address = GetProcAddress(library, "_getVapourSynthAPI@4");
  return reinterpret_cast<VSGetVapourSynthAPI>(reinterpret_cast<void*>(address));
#else
#ifdef __APPLE__
  void* library = dlopen("libvapoursynth.dylib", RTLD_NOW);
#else
  void* library = dlopen("libvapoursynth.so", RTLD_NOW);
#endif
  return library ? reinterpret_cast<VSGetVapourSynthAPI>(dlsym(library, "getVapourSynthAPI")) : nullptr;
#endif
}

} // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    printf("usage: plugin_test <plugin file, full path> [rounds]\n");
    return 2;
  }
  setvbuf(stdout, nullptr, _IONBF, 0); // everything is visible if it crashes

  if (avs.load() && (env = avs.create_script_environment()) != nullptr) {
    printf("AviSynth interface %d.%d\n", avs.interface_version, avs.interface_bugfix);
    avs_eval("ClearAutoloadDirs()");
    AVS_Value loaded = avs_eval(std::string("LoadPlugin(\"") + argv[1] + "\")");
    if (avs.avs_val_is_error(loaded)) // classic AviSynth 2.6 has another function for C plugins
      loaded = avs_eval(std::string("LoadCPlugin(\"") + argv[1] + "\")");
    if (avs.avs_val_is_error(loaded)) {
      printf("AviSynth: %s\n", avs.avs_get_as_error(loaded));
      return 1;
    }
  }
  else
    printf("AviSynth+ not found: %s\n", avs.error());

  const VSGetVapourSynthAPI get_api = load_vapoursynth();
  vsapi = get_api ? get_api(VAPOURSYNTH_API_VERSION) : nullptr;
  core = vsapi ? vsapi->createCore(ccfDisableAutoLoading) : nullptr;
  if (core) {
    vsapi->addLogHandler(vs_message, nullptr, nullptr, core);
    VSCoreInfo info;
    vsapi->getCoreInfo(core, &info);
    printf("VapourSynth R%d\n", info.core);
    VSMap* args = vsapi->createMap();
    vsapi->mapSetData(args, "path", argv[1], -1, dtUtf8, maReplace);
    VSMap* result = vsapi->invoke(vsapi->getPluginByID("com.vapoursynth.std", core), "LoadPlugin", args);
    if (const char* error = vsapi->mapGetError(result)) {
      printf("VapourSynth: %s\n", error);
      return 1;
    }
    vsapi->freeMap(result);
    vsapi->freeMap(args);
    VSPlugin* plugin = vsapi->getPluginByNamespace("removedirt", core);
    for (VSPluginFunction* f = vsapi->getNextPluginFunction(nullptr, plugin); f; f = vsapi->getNextPluginFunction(f, plugin))
      printf("%s(%s)\n", vsapi->getPluginFunctionName(f), vsapi->getPluginFunctionArguments(f));
  }
  else
    printf("VapourSynth with API 4 not found\n");
  if (!env && !core)
    return 2;

  test_filters(argc > 2 ? atoi(argv[2]) : 500);
  test_errors();
  if (core)
    vsapi->freeCore(core); // tells about frames and nodes which were not released
  printf(bad ? "FAILED (%d)\n" : "OK\n", bad);
  fflush(stdout);
  _Exit(bad ? 1 : 0); // no clean-up of the AviSynth environment and its threads: only the filters are tested
}
