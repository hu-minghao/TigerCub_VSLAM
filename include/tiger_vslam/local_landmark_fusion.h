#ifndef TIGER_VSLAM_LOCAL_LANDMARK_FUSION_H_
#define TIGER_VSLAM_LOCAL_LANDMARK_FUSION_H_

#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include "tiger_vslam/aliases.h"
#include "tiger_vslam/local_mapping_backend.h"

namespace keyframe {
struct LocalLandmarkFusionProposal {
  std::vector<std::pair<int, int>> pairs;
  size_t candidate_frames = 0, neighborhood_scans = 0, pair_checks = 0;
  size_t next_cursor = 0;
  bool budget_exhausted = false;
};

// Uses a bounded neighborhood of the current keyframe. Each candidate still
// requires independent owner validation at commit time.
LocalLandmarkFusionProposal ProposeLocalLandmarkFusion(
    LocalMapReadView map, const std::shared_ptr<const AliasRevision>& aliases,
    size_t cursor = 0);
}  // namespace keyframe
#endif  // TIGER_VSLAM_LOCAL_LANDMARK_FUSION_H_
