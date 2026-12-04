#ifndef VSLAM_EXTRAS_STEREO_LOOP_GEOMETRY_H_
#define VSLAM_EXTRAS_STEREO_LOOP_GEOMETRY_H_

#include <functional>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/loop_constraint.h"
#include "extras/vslam_keyframe_localization/loop_features.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"

namespace keyframe {
class FeatureParallelExecutor;

struct LoopPointPair {
  int reference_feature = -1;
  int current_feature = -1;
  int reference_point = -1;
  int current_point = -1;
};

struct LoopGeometryResult {
  int reference = -1;
  int current = -1;
  bool accepted = false;
  CameraPose current_from_reference;
  int matches = 0;
  int inliers = 0;
  std::string reason;
  std::vector<LoopPointPair> pairs;
  std::vector<LoopMatchPixel> match_pixels;
  LoopConstraint constraint;
};

LoopGeometryResult VerifyStereoLoop(
    const Camera& camera, const LoopFeatures& reference,
    const LoopFeatures& current, const StereoMapFusion& fusion,
    const std::function<void()>& checkpoint = {},
    FeatureParallelExecutor* parallel = nullptr,
    std::shared_ptr<const StereoModelContext> raw = {});

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_STEREO_LOOP_GEOMETRY_H_
