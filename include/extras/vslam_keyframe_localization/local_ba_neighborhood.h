#ifndef VSLAM_KEYFRAME_LOCAL_BA_NEIGHBORHOOD_H_
#define VSLAM_KEYFRAME_LOCAL_BA_NEIGHBORHOOD_H_

#include <cstddef>
#include <string>

#include "extras/vslam_keyframe_localization/local_bundle_budget.h"

namespace keyframe {
inline constexpr size_t kLocalBaCandidateFrameLimit = 64;
inline constexpr size_t kLocalBaCandidateScanLimit = 24000;
const char* LocalBaNeighborhoodName(LocalBaNeighborhood mode);
LocalBaNeighborhood ParseLocalBaNeighborhood(const std::string& value);
// Bounded sparse activity collection and an independently bounded history
// score.
LocalBundleSelection SelectNeighborhoodBundle(
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const std::vector<int>& keys, int window, const LocalBaBudget& budget);
}  // namespace keyframe
#endif
