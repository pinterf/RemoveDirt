// RemoveDirt: VapourSynth front end (API 4). The filters are in rd_filter.cpp.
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

// VS_USE_API_41 and higher are not defined: the plugin asks for API 4.0, which every VapourSynth from R55 on has.
// VapourSynth rejects a plugin with a higher minor version than its own.
#include "vapoursynth/VapourSynth4.h"
#include "rd_cpu.h"
#include "rd_filter.h"

#include <cstdint>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr int PLUGIN_VERSION = VS_MAKE_VERSION(1, 2);

struct FreeNode {
  const VSAPI* vsapi;
  void operator()(VSNode* node) const { vsapi->freeNode(node); }
};
struct FreeFrame {
  const VSAPI* vsapi;
  void operator()(const VSFrame* frame) const { vsapi->freeFrame(frame); }
};
using NodePtr = std::unique_ptr<VSNode, FreeNode>;
using FramePtr = std::unique_ptr<const VSFrame, FreeFrame>;

struct Instance {
  std::unique_ptr<removedirt::Filter> filter;
  std::vector<NodePtr> nodes; // all clip parameters, the ones which are not given are empty
};

removedirt::ClipInfo clip_info(const VSVideoInfo* vi) {
  const VSVideoFormat& format = vi->format;
  removedirt::ClipInfo info{};
  info.width = vi->width;
  info.height = vi->height;
  info.num_frames = vi->numFrames;
  info.is_planar = true;
  info.plane_count = format.numPlanes;
  info.bits = format.bitsPerSample;
  info.is_float = format.sampleType == stFloat;
  info.is_rgb = format.colorFamily == cfRGB;
  info.subsampling_w = format.subSamplingW;
  info.subsampling_h = format.subSamplingH;
  return info;
}

// The frames of the plan are ready, they were requested before
class Frames final : public removedirt::FrameAccess {
  const Instance& instance;
  const removedirt::FramePlan& plan;
  VSFrameContext* const context;
  VSCore* const core;
  const VSAPI* const vsapi;
  std::vector<FramePtr> sources; // the owners

  const VSFrame* get(int index) {
    const removedirt::FrameRequest& request = plan.requests[index];
    sources.emplace_back(vsapi->getFrameFilter(request.n, instance.nodes[request.clip].get(), context), FreeFrame{ vsapi });
    return sources.back().get();
  }

public:
  FramePtr writable;

  Frames(const Instance& _instance, const removedirt::FramePlan& _plan, VSFrameContext* _context, VSCore* _core, const VSAPI* _vsapi)
    : instance(_instance), plan(_plan), context(_context), core(_core), vsapi(_vsapi), writable(nullptr, FreeFrame{ _vsapi }) {}

  removedirt::SrcFrame source(int index) override {
    const VSFrame* const frame = get(index);
    removedirt::SrcFrame planes{};
    for (int i = 0; i < vsapi->getVideoFrameFormat(frame)->numPlanes; ++i)
      planes[i] = { vsapi->getReadPtr(frame, i), vsapi->getStride(frame, i) };
    return planes;
  }

  removedirt::DstFrame output() override {
    VSFrame* const frame = vsapi->copyFrame(get(0), core); // with the frame properties
    writable.reset(frame);
    removedirt::DstFrame planes{};
    for (int i = 0; i < vsapi->getVideoFrameFormat(frame)->numPlanes; ++i)
      planes[i] = { vsapi->getWritePtr(frame, i), vsapi->getStride(frame, i) };
    return planes;
  }
};

// ------------------------------------------------------------
// Called by VapourSynth: no exception may leave these functions
// ------------------------------------------------------------

// frame_data[0]: the clip with the output frame + 1, when it was requested after the decision; 0 before
const VSFrame* VS_CC get_frame(int n, int activation, void* data, void** frame_data, VSFrameContext* context, VSCore* core, const VSAPI* vsapi) {
  const Instance& instance = *static_cast<const Instance*>(data);
  try {
    if (activation == arInitial) {
      const removedirt::FramePlan plan = instance.filter->plan(n);
      for (const removedirt::FrameRequest& request : plan)
        vsapi->requestFrameFilter(request.n, instance.nodes[request.clip].get(), context);
      if (plan.pass_through)
        frame_data[0] = reinterpret_cast<void*>(static_cast<intptr_t>(plan.requests[0].clip) + 1);
    }
    else if (activation == arAllFramesReady) {
      if (frame_data[0])
        return vsapi->getFrameFilter(n, instance.nodes[reinterpret_cast<intptr_t>(frame_data[0]) - 1].get(), context);

      const removedirt::FramePlan plan = instance.filter->plan(n);
      Frames frames(instance, plan, context, core, vsapi);
      const int result = instance.filter->process(n, frames);
      if (result == removedirt::Filter::OUTPUT)
        return frames.writable.release();
      // Only now: the other clips do not have to make a frame which is not needed
      frame_data[0] = reinterpret_cast<void*>(static_cast<intptr_t>(result) + 1);
      vsapi->requestFrameFilter(n, instance.nodes[result].get(), context);
    }
  }
  catch (const std::exception& e) {
    vsapi->setFilterError((std::string("RemoveDirt: ") + e.what()).c_str(), context);
  }
  return nullptr;
}

void VS_CC free_filter(void* data, VSCore*, const VSAPI*) {
  delete static_cast<Instance*>(data);
}

// user_data: the FilterDefinition
void VS_CC create_filter(const VSMap* in, VSMap* out, void* user_data, VSCore* core, const VSAPI* vsapi) {
  const removedirt::FilterDefinition& definition = *static_cast<const removedirt::FilterDefinition*>(user_data);
  try {
    auto instance = std::make_unique<Instance>();
    removedirt::Arguments arguments;
    arguments.cpu = removedirt::detect_cpu();
    for (const removedirt::Parameter& parameter : definition.parameters) {
      const bool defined = vsapi->mapNumElements(in, parameter.name) > 0;
      if (parameter.type == 'c') {
        instance->nodes.emplace_back(defined ? vsapi->mapGetNode(in, parameter.name, 0, nullptr) : nullptr, FreeNode{ vsapi });
        arguments.clips.emplace_back();
        if (!defined)
          continue;
        const VSVideoInfo* const vi = vsapi->getVideoInfo(instance->nodes.back().get());
        if (vi->format.colorFamily == cfUndefined || vi->width == 0 || vi->height == 0)
          throw std::runtime_error(std::string(definition.name) + ": clips must have a constant format and size");
        arguments.clips.back() = clip_info(vi);
      }
      else if (!defined)
        continue;
      else if (parameter.type == 'f')
        arguments.values.emplace_back(parameter.name, vsapi->mapGetFloat(in, parameter.name, 0, nullptr));
      else
        arguments.values.emplace_back(parameter.name, vsapi->mapGetIntSaturated(in, parameter.name, 0, nullptr));
    }
    instance->filter = definition.create(arguments);

    VSVideoInfo vi = *vsapi->getVideoInfo(instance->nodes[0].get());
    vi.numFrames = instance->filter->num_frames();

    std::vector<VSFilterDependency> dependencies;
    for (const NodePtr& node : instance->nodes)
      if (node) // most of them are requested at n - 1, n and n + 1, or only for some of the frames
        dependencies.push_back({ node.get(), rpGeneral });
    vsapi->createVideoFilter(out, definition.name, &vi, get_frame, free_filter, fmParallel,
      dependencies.data(), (int)dependencies.size(), instance.get(), core);
    instance.release(); // belongs to the node, free_filter deletes it
  }
  catch (const std::exception& e) {
    vsapi->mapSetError(out, e.what());
  }
}

// clip:vnode;dist:int:opt;...
std::string vs_parameters(const removedirt::FilterDefinition& definition) {
  std::string text;
  for (const removedirt::Parameter& parameter : definition.parameters)
    if (!parameter.avisynth_only)
      text += std::string(parameter.name) + (parameter.type == 'c' ? ":vnode" : parameter.type == 'f' ? ":float" : ":int") +
        (parameter.optional ? ":opt;" : ";");
  return text;
}

} // namespace

VS_EXTERNAL_API(void) VapourSynthPluginInit2(VSPlugin* plugin, const VSPLUGINAPI* vspapi) {
  vspapi->configPlugin("com.vapoursynth.removedirt", "removedirt", "RemoveDirt for Avisynth/Vapoursynth",
    PLUGIN_VERSION, VAPOURSYNTH_API_VERSION, 0, plugin);
  for (const removedirt::FilterDefinition& definition : removedirt::filter_definitions())
    vspapi->registerFunction(definition.name, vs_parameters(definition).c_str(), "clip:vnode;", create_filter,
      const_cast<removedirt::FilterDefinition*>(&definition), plugin);
}
