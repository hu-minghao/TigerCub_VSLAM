#ifndef VSLAM_KEYFRAME_KEYFRAME_POLICY_H_
#define VSLAM_KEYFRAME_KEYFRAME_POLICY_H_

#include "extras/vslam_keyframe_localization/local_mapping_types.h"
#include "extras/vslam_keyframe_localization/stereo_keyframe.h"
#include "extras/vslam_keyframe_localization/tracking_result.h"

namespace keyframe {
// Pure evidence evaluation. Backend admission owns all resource decisions.
class KeyframePolicy {
 public:
  KeyframePolicy(Camera camera,
                 std::shared_ptr<const StereoModelContext> context = {},
                 int feature_target = 1200);
  size_t CountNear(const std::vector<Observation>& observations) const;
  size_t CountNear(const std::vector<StereoSeed>& seeds) const;
  bool NeedsNearProbe(const TrackingResult& result, const StereoFrame* last,
                      const KeyframeDemand& demand, int feature_target) const;
  void AddNearSupply(KeyframeDemand& demand,
                     const std::vector<StereoSeed>& seeds) const;
  KeyframeDemand Evaluate(const TrackingResult& result, const StereoFrame* last,
                          int gap, const std::vector<StereoSeed>& seeds,
                          bool seed_probe,
                          const BackendResources& resources) const;

 private:
  StereoKeyframeInserter near_counter_;
  bool raw_;
  double near_depth_;
  int minimum_tracked_;
};
}  // namespace keyframe
#endif
