#ifndef VSLAM_EXTRAS_LOOP_FUSION_MATCHES_H_
#define VSLAM_EXTRAS_LOOP_FUSION_MATCHES_H_

#include <vector>

#include "extras/vslam_keyframe_localization/stereo_loop_geometry.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"

namespace keyframe {
class StereoFactorFactory;

std::vector<Observation> PrepareLoopFusionMatches(
    const LoopGeometryResult& geometry, const std::vector<StereoFrame>& frames,
    const std::vector<Landmark>& points, const StereoMapFusion& fusion,
    const StereoFactorFactory* reprojection);

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_LOOP_FUSION_MATCHES_H_
