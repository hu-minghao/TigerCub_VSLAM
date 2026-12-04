#ifndef VSLAM_EXTRAS_STEREO_POSE_GRAPH_H_
#define VSLAM_EXTRAS_STEREO_POSE_GRAPH_H_

#include <array>
#include <functional>
#include <optional>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {
struct StereoPoseGraphEdge {
  int from = -1;
  int to = -1;
  CameraPose measurement;
  // Explicit engineering weights with units, not calibrated covariances.
  double translation_sigma_m = .05;
  double rotation_sigma_rad = .015;
  bool loop = false;
  std::optional<std::array<double, 6>> information_diagonal = std::nullopt;
};

struct StereoPoseGraphResult {
  bool usable = false;
  double initial_cost = 0;
  double final_cost = 0;
  int iterations = 0;
  std::vector<CameraPose> poses;
  bool budget_exhausted = false;
};

StereoPoseGraphResult OptimizeStereoPoseGraph(
    const std::vector<CameraPose>& initial,
    const std::vector<StereoPoseGraphEdge>& edges, int iterations = 50,
    const std::function<void()>& checkpoint = {},
    const std::function<void(int, int)>& progress = {});
StereoPoseGraphResult OptimizeStereoPoseGraph(
    const std::vector<CameraPose>& initial,
    const std::vector<StereoPoseGraphEdge>& edges, int iterations,
    const std::function<void()>& checkpoint,
    const std::function<void(int, int)>& progress, double time_budget_ms);
}  // namespace keyframe

#endif
