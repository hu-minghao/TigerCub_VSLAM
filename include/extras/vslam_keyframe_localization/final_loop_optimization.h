#ifndef VSLAM_EXTRAS_FINAL_LOOP_OPTIMIZATION_H_
#define VSLAM_EXTRAS_FINAL_LOOP_OPTIMIZATION_H_

#include <limits>

#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/stereo_loop_geometry.h"
#include "extras/vslam_keyframe_localization/stereo_pose_graph.h"

namespace keyframe {

struct FinalLoopOptimizationResult {
  bool usable = false;
  std::string reason;
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  StereoMapFusion fusion;
  std::vector<CameraPose> graph_only_poses;
  size_t optimized_points = 0;
  size_t updated_points = 0;
  size_t merged_points = 0;
  size_t cross_loop_points = 0;
  size_t pixel_observations = 0;
  size_t validation_observations = 0;
  double initial_pixel_rmse = std::numeric_limits<double>::quiet_NaN();
  double final_pixel_rmse = std::numeric_limits<double>::quiet_NaN();
};

// Prepares an independent candidate. It never writes to map or online_fusion.
FinalLoopOptimizationResult OptimizeFinalLoops(
    LocalMapReadView map, const StereoFactorFactory& factory,
    const StereoMapFusion& online_fusion,
    const std::vector<StereoPoseGraphEdge>& online_edges,
    const std::vector<LoopGeometryResult>& new_loops,
    const std::function<void()>& checkpoint = {}, double time_budget_ms = 0,
    const std::vector<int>& archived_hosts = {},
    const std::vector<std::vector<int>>& archived_points = {},
    const std::vector<StereoFrame>& archived_endpoints = {});

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_FINAL_LOOP_OPTIMIZATION_H_
