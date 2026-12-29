// RemoveDirt: AviSynth front end. The filters are in rd_filter.cpp.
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

// A C plugin: the AviSynth C interface through avsc::Library, nothing is linked. One DLL works with an AviSynth built with
// any compiler. AviSynth+ 3.7.4+ (V11) calls avisynth_c_plugin_init2, older ones and classic 2.6 (LoadCPlugin)
// avisynth_c_plugin_init.

// The loader includes windows.h. Without the OLE headers: the ones of the Windows XP SDK do not compile with /permissive-
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include "avisynth_c_loader.hpp" // instead of avisynth_c.h
#include "rd_filter.h"

#include <algorithm>
#include <atomic>
#include <climits>
#include <cstdint>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

// The AviSynth which loads the plugin: function pointers and version flags. Set once in init_plugin, then read-only.
avsc::Library lib;
// File-scope atomic: no TLS, no thread-safe local-static initialization is needed (Windows XP)
std::atomic_flag init_lock = ATOMIC_FLAG_INIT;
const std::array<removedirt::FilterDefinition, 2>& definitions = removedirt::filter_definitions();

struct ReleaseClip { void operator()(AVS_Clip* clip) const { lib.avs_release_clip(clip); } };
struct ReleaseFrame { void operator()(AVS_VideoFrame* frame) const { lib.avs_release_video_frame(frame); } };
using ClipPtr = std::unique_ptr<AVS_Clip, ReleaseClip>;
using FramePtr = std::unique_ptr<AVS_VideoFrame, ReleaseFrame>;

// What belongs to a clip of ours: AVS_FilterInfo::user_data
struct Instance {
  std::unique_ptr<removedirt::Filter> filter;
  std::vector<ClipPtr> clips; // all clip parameters, the ones which are not given are empty
  int plane_ids[3];
  int plane_count;
};

removedirt::ClipInfo clip_info(const AVS_VideoInfo* vi) {
  removedirt::ClipInfo info{};
  info.width = vi->width;
  info.height = vi->height;
  info.num_frames = vi->num_frames;
  info.is_planar = avs_is_planar(vi) != 0;
  if (!info.is_planar)
    return info;
  info.plane_count = lib.avs_num_components(vi) <= 2 ? 1 : 3; // Y, YA: 1
  info.bits = lib.avs_bits_per_component(vi);
  info.is_float = info.bits == 32 || lib.avs_is_float16(vi);
  info.is_rgb = lib.avs_is_planar_rgb(vi) || lib.avs_is_planar_rgba(vi);
  if (info.plane_count == 3 && !info.is_rgb) {
    info.subsampling_w = lib.avs_get_plane_width_subsampling(vi, AVS_PLANAR_U);
    info.subsampling_h = lib.avs_get_plane_height_subsampling(vi, AVS_PLANAR_U);
  }
  return info;
}

removedirt::CpuFeatures cpu_features(AVS_ScriptEnvironment* env) {
  const int64_t flags = lib.get_cpu_flags_ex(env);
  const auto has = [flags](int64_t mask) { return (flags & mask) == mask; };
  removedirt::CpuFeatures cpu{};
  // x86 and ARM use the same bits for different features
#if defined(INTEL_INTRINSICS)
  cpu.sse2 = has(AVS_CPU_SSE2);
  cpu.avx2 = has(AVS_CPUF_AVX2);
#elif defined(NEON_INTRINSICS)
  cpu.neon = has(AVS_CPUF_ARM_NEON);
#else
  (void)has;
#endif
  return cpu;
}

// AviSynth keeps a copy of the text
const char* save_string(AVS_ScriptEnvironment* env, const std::string& text) {
  const char* saved = lib.avs_save_string(env, text.c_str(), -1);
  return saved ? saved : "RemoveDirt: error";
}

FramePtr get_source(const ClipPtr& clip, int n) {
  FramePtr frame(lib.avs_get_frame(clip.get(), n));
  if (!frame) {
    const char* error = lib.avs_clip_get_error(clip.get());
    throw std::runtime_error(error ? error : "RemoveDirt: no frame from the source clip");
  }
  return frame;
}

// The source frames are requested when the filter asks for them: some of them are not needed for every frame
class Frames final : public removedirt::FrameAccess {
  const Instance& instance;
  const removedirt::FramePlan& plan;
  AVS_ScriptEnvironment* const env;
  FramePtr sources[4];

public:
  FramePtr writable;

  Frames(const Instance& _instance, const removedirt::FramePlan& _plan, AVS_ScriptEnvironment* _env)
    : instance(_instance), plan(_plan), env(_env) {}

  removedirt::SrcFrame source(int index) override {
    FramePtr& frame = sources[index];
    if (!frame)
      frame = get_source(instance.clips[plan.requests[index].clip], plan.requests[index].n);
    removedirt::SrcFrame planes{};
    for (int i = 0; i < instance.plane_count; ++i)
      planes[i] = { lib.avs_get_read_ptr_p(frame.get(), instance.plane_ids[i]), lib.avs_get_pitch_p(frame.get(), instance.plane_ids[i]) };
    return planes;
  }

  removedirt::DstFrame output() override {
    AVS_VideoFrame* frame = get_source(instance.clips[plan.requests[0].clip], plan.requests[0].n).release();
    lib.avs_make_writable(env, &frame); // with the frame properties. A copy only if somebody else has the frame, too
    writable.reset(frame);
    removedirt::DstFrame planes{};
    for (int i = 0; i < instance.plane_count; ++i) {
      planes[i] = { lib.avs_get_write_ptr_p(frame, instance.plane_ids[i]), lib.avs_get_pitch_p(frame, instance.plane_ids[i]) };
      if (!planes[i].ptr)
        throw std::runtime_error("RemoveDirt: no memory for a new frame");
    }
    return planes;
  }
};

FramePtr process_frame(AVS_FilterInfo* fi, int n) {
  const Instance& instance = *static_cast<const Instance*>(fi->user_data);
  n = std::clamp(n, 0, fi->vi.num_frames - 1);
  const removedirt::FramePlan plan = instance.filter->plan(n);
  if (plan.pass_through)
    return get_source(instance.clips[plan.requests[0].clip], n);
  Frames frames(instance, plan, fi->env);
  const int result = instance.filter->process(n, frames);
  return result == removedirt::Filter::OUTPUT ? std::move(frames.writable) : get_source(instance.clips[result], n);
}

// ------------------------------------------------------------
// Called by AviSynth: no exception may leave these functions
// ------------------------------------------------------------

AVS_VideoFrame* AVSC_CC get_frame(AVS_FilterInfo* fi, int n) {
  // before V10 AviSynth looks only at fi->error, it must be set on every failure
  try {
    return process_frame(fi, n).release();
  }
  catch (const std::exception& e) {
    fi->error = save_string(fi->env, e.what());
  }
  catch (...) {
    fi->error = "RemoveDirt: unknown error";
  }
  return nullptr;
}

int AVSC_CC set_cache_hints(AVS_FilterInfo*, int cachehints, int) {
  return cachehints == AVS_CACHE_GET_MTMODE ? AVS_MT_NICE_FILTER : 0;
}

void AVSC_CC free_filter(AVS_FilterInfo* fi) {
  delete static_cast<Instance*>(fi->user_data);
  fi->user_data = nullptr;
}

// SCSelect(clip, sbegin, send, gmotion, cache, gcache): the caches of classic AviSynth 2.6
void set_classic_caches(const std::vector<ClipPtr>& clips, const removedirt::Arguments& arguments) {
  const auto set = [&](int clip, int range) {
    if (range >= 0)
      lib.avs_set_cache_hints(clips[clip].get(), AVS_CACHE_GENERIC, range);
  };
  set(1, 0);
  set(2, 0);
  set(3, arguments.get_int("gcache", 0));
  set(0, arguments.get_int("cache", 2));
}

// user_data: the FilterDefinition
AVS_Value AVSC_CC create_filter(AVS_ScriptEnvironment* env, AVS_Value args, void* user_data) {
  const removedirt::FilterDefinition& definition = *static_cast<const removedirt::FilterDefinition*>(user_data);
  try {
    auto instance = std::make_unique<Instance>();
    removedirt::Arguments arguments;
    arguments.cpu = cpu_features(env);
    int index = 0;
    for (const removedirt::Parameter& parameter : definition.parameters) {
      const AVS_Value value = lib.avs_get_array_elt(args, index++); // belongs to args, not released
      const bool defined = lib.avs_val_defined(value) != 0;
      if (parameter.type == 'c') {
        instance->clips.emplace_back(defined ? lib.avs_take_clip(value, env) : nullptr);
        arguments.clips.emplace_back();
        if (defined)
          arguments.clips.back() = clip_info(lib.avs_get_video_info(instance->clips.back().get()));
      }
      else if (!defined)
        continue;
      else if (parameter.type == 'b')
        arguments.values.emplace_back(parameter.name, lib.avs_get_as_bool(value) ? 1 : 0);
      else if (parameter.type == 'f')
        arguments.values.emplace_back(parameter.name, lib.avs_get_as_float(value));
      else // an integer may arrive as a 64 bit value
        arguments.values.emplace_back(parameter.name, (double)std::clamp<int64_t>(lib.avs_get_as_long(value), INT_MIN, INT_MAX));
    }
    instance->filter = definition.create(arguments);
    if (&definition == &definitions[0])
      set_classic_caches(instance->clips, arguments);

    const removedirt::ClipInfo& info = *arguments.clips[0];
    const int yuv[3] = { AVS_PLANAR_Y, AVS_PLANAR_U, AVS_PLANAR_V }, rgb[3] = { AVS_PLANAR_R, AVS_PLANAR_G, AVS_PLANAR_B };
    std::copy_n(info.is_rgb ? rgb : yuv, 3, instance->plane_ids);
    instance->plane_count = info.plane_count;

    AVS_FilterInfo* fi = nullptr;
    const ClipPtr clip(lib.avs_new_c_filter(env, &fi, lib.avs_get_array_elt(args, 0), 1)); // fi->vi: the one of the first clip
    fi->vi.num_frames = instance->filter->num_frames();
    fi->get_frame = get_frame;
    fi->set_cache_hints = set_cache_hints;
    fi->free_filter = free_filter;
    fi->user_data = instance.release();
    return lib.avs_new_value_clip(clip.get());
  }
  catch (const std::exception& e) {
    return avs_new_value_error(save_string(env, e.what()));
  }
  catch (...) {
    return avs_new_value_error("RemoveDirt: unknown error");
  }
}

// cc[neighbour]c...
std::string avs_parameters(const removedirt::FilterDefinition& definition) {
  std::string text;
  for (const removedirt::Parameter& parameter : definition.parameters) {
    if (parameter.optional)
      text += std::string("[") + parameter.name + "]";
    text += parameter.type;
  }
  return text;
}

const char* init_plugin(AVS_ScriptEnvironment* env, bool called_from_init2) {
  while (init_lock.test_and_set(std::memory_order_acquire)) {}
  // the AviSynth which is loading the plugin; never load one by name (another copy, or none, on POSIX)
  const bool bound = lib.loaded() || lib.bind_plugin();
  if (bound && lib.interface_version == 0)
    lib.detect_plugin_env(env, called_from_init2);
  init_lock.clear(std::memory_order_release);
  if (!bound)
    return "RemoveDirt: AviSynth is not loaded";

  // for every environment
  for (const removedirt::FilterDefinition& definition : definitions)
    lib.avs_add_function(env, definition.name, save_string(env, avs_parameters(definition)), create_filter,
      const_cast<removedirt::FilterDefinition*>(&definition));
  return "RemoveDirt: removes dirt from film clips";
}

} // namespace

// AviSynth V10 and below, classic 2.6
AVSC_EXPORT const char* AVSC_CC avisynth_c_plugin_init(AVS_ScriptEnvironment* env) {
  return init_plugin(env, false);
}

// AviSynth V11+ (3.7.4+) looks for this first
AVSC_EXPORT const char* AVSC_CC avisynth_c_plugin_init2(AVS_ScriptEnvironment* env) {
  return init_plugin(env, true);
}
