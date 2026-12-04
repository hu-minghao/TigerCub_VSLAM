#ifndef TIGER_VSLAM_KEYFRAME_NEIGHBORHOOD_H_
#define TIGER_VSLAM_KEYFRAME_NEIGHBORHOOD_H_

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include "tiger_vslam/euroc.h"

namespace keyframe {
struct NeighborhoodReference {
  int point;
  Vector3 position;
  Vector3 center;
};

struct KeyframeNeighborhood {
  std::vector<int> ranked_ids;
  size_t scanned_observations = 0;
  bool scan_truncated = false;
};

// Candidates are ordered oldest to newest; the result is best first. Every
// inspected observation consumes the scan budget, including unusable links
// and aliases. The reference supplies the stable point identity and view used
// for overlap and baseline, independently of the camera's measurement domain.
KeyframeNeighborhood RankKeyframeNeighborhood(
    const std::vector<const StereoFrame*>& chronological, size_t scan_limit,
    LocalBaNeighborhood mode,
    const std::function<std::optional<NeighborhoodReference>(int)>& reference,
    bool require_shared);
}  // namespace keyframe
#endif  // TIGER_VSLAM_KEYFRAME_NEIGHBORHOOD_H_
