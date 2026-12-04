#ifndef TIGER_VSLAM_LOOP_FUSION_MATCHES_H_
#define TIGER_VSLAM_LOOP_FUSION_MATCHES_H_

#include <vector>

#include "tiger_vslam/stereo_loop_geometry.h"
#include "tiger_vslam/stereo_map_fusion.h"

namespace keyframe {
class StereoFactorFactory;

std::vector<Observation> PrepareLoopFusionMatches(
    const LoopGeometryResult& geometry, const std::vector<StereoFrame>& frames,
    const std::vector<Landmark>& points, const StereoMapFusion& fusion,
    const StereoFactorFactory* reprojection);

}  // namespace keyframe

#endif  // TIGER_VSLAM_LOOP_FUSION_MATCHES_H_
