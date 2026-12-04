#ifndef VSLAM_EXTRAS_STEREO_LOOP_GEOMETRY_REFINEMENT_H_
#define VSLAM_EXTRAS_STEREO_LOOP_GEOMETRY_REFINEMENT_H_

#include <functional>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe::loop_geometry_internal {

struct RefinementResult {
  bool usable = false;
  CameraPose pose;
};

RefinementResult RefineStereoPose(
    const Camera& camera, const std::vector<Vector3>& source_points,
    const std::vector<Observation>& target_observations,
    const CameraPose& initial, const std::function<void()>& checkpoint,
    const std::shared_ptr<const StereoModelContext>& raw = {});

RefinementResult RefineFourViewPose(
    const Camera& camera, const std::vector<Vector3>& reference_points,
    const std::vector<Observation>& reference_observations,
    const std::vector<Vector3>& current_points,
    const std::vector<Observation>& current_observations,
    const CameraPose& initial, const std::function<void()>& checkpoint,
    const std::shared_ptr<const StereoModelContext>& raw = {});

}  // namespace keyframe::loop_geometry_internal

#endif  // VSLAM_EXTRAS_STEREO_LOOP_GEOMETRY_REFINEMENT_H_
