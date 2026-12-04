#ifndef TIGER_VSLAM_STEREO_JOINT_H_
#define TIGER_VSLAM_STEREO_JOINT_H_

#include "tiger_vslam/euroc.h"

namespace keyframe {
// Includes ordinary-frame observations. Frames at/before begin stay fixed but
// constrain the selected points; frame zero fixes the world-coordinate gauge.
class JointStereoOptimizer {
 public:
  explicit JointStereoOptimizer(
      Camera camera, std::shared_ptr<const StereoFactorFactory> factory = {})
      : camera_(camera), factory_(std::move(factory)) {}
  // Reports actual pose, selected point or observation pruning changes.
  bool Optimize(std::vector<StereoFrame>& frames, std::vector<Landmark>& points,
                int begin, int iterations,
                const std::function<void()>& checkpoint = {}) const;

 private:
  Camera camera_;
  std::shared_ptr<const StereoFactorFactory> factory_;
};
}  // namespace keyframe
#endif
