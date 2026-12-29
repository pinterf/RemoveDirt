// RemoveDirt filters: parameters, checks and what happens for a frame, no AviSynth or VapourSynth dependency.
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

#ifndef RD_FILTER_H
#define RD_FILTER_H

#include "rd_core.h"

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// How a host (AviSynth, VapourSynth) uses the filters:
// - it registers the functions of filter_definitions
// - on a call it collects the given parameters in Arguments, and calls FilterDefinition::create.
//   Any error is a std::exception, its text is for the user
// - for output frame n it calls Filter::plan(n). Either a frame of a source clip is the output, or it calls Filter::process(),
//   which gets the frames of the plan through FrameAccess
namespace removedirt {

struct ClipInfo {
  int width;
  int height;
  int num_frames;
  int plane_count; // without alpha: 1 or 3
  int bits;        // per sample
  bool is_float;
  bool is_planar;
  bool is_rgb;
  int subsampling_w, subsampling_h; // of U and V, log2

  // all but the number of frames
  bool same_format(const ClipInfo& other) const;
};

// The parameters which were given in the script
struct Arguments {
  std::vector<std::optional<ClipInfo>> clips; // all clip parameters of the definition, in that order
  std::vector<std::pair<std::string, double>> values; // integers are exact, bool: 0, 1
  CpuFeatures cpu;

  std::optional<double> find(const char* name) const;
  int get_int(const char* name, int default_value) const;
  bool get_bool(const char* name, bool default_value) const;
};

struct FrameRequest {
  int clip; // index in Arguments::clips
  int n;
};

struct FramePlan {
  std::array<FrameRequest, 4> requests;
  int count;
  bool pass_through; // the only frame of the list is the output frame

  const FrameRequest* begin() const { return requests.data(); }
  const FrameRequest* end() const { return requests.data() + count; }
};

// The frames of a plan, implemented by the host for one call of Filter::process()
class FrameAccess {
public:
  virtual ~FrameAccess() = default;
  // index: in FramePlan::requests. AviSynth asks the source clip for the frame here, not earlier
  virtual SrcFrame source(int index) = 0;
  // A writable copy of the first frame in FramePlan::requests, with its frame properties and its alpha plane
  virtual DstFrame output() = 0;
};

class Filter {
public:
  // Result of process(): the frame of FrameAccess::output(), or the index of a clip, where frame n is the output frame
  static constexpr int OUTPUT = -1;

  virtual ~Filter() = default;
  Filter(const Filter&) = delete;
  Filter& operator=(const Filter&) = delete;

  int num_frames() const { return frames; } // the format is the one of the first clip

  // Both can be called from any thread
  virtual FramePlan plan(int n) const = 0;
  virtual int process(int n, FrameAccess& access) const = 0;

protected:
  int frames = 0;

  Filter() = default;
};

struct Parameter {
  const char* name;
  char type;                  // as in AviSynth: c clip, i integer, b bool, f float
  bool optional;              // the others have no name in AviSynth
  bool avisynth_only = false; // only for old scripts
};

// One script function
struct FilterDefinition {
  const char* name;
  std::vector<Parameter> parameters;
  std::unique_ptr<Filter> (*create)(const Arguments& args);
};

const std::array<FilterDefinition, 2>& filter_definitions();

} // namespace removedirt

#endif // RD_FILTER_H
