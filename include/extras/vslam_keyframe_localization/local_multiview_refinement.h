#ifndef VSLAM_KEYFRAME_LOCAL_MULTIVIEW_REFINEMENT_H_
#define VSLAM_KEYFRAME_LOCAL_MULTIVIEW_REFINEMENT_H_

#include <cstddef>

namespace keyframe {
struct LocalMultiviewStatistics {
  size_t candidate_frames = 0, neighborhood_scans = 0, observation_scans = 0;
  size_t candidates = 0, refined = 0, next_cursor = 0;
  bool budget_exhausted = false;
};
}  // namespace keyframe
#endif
