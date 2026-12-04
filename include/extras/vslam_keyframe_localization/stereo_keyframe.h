#ifndef VSLAM_EXTRAS_STEREO_KEYFRAME_H_
#define VSLAM_EXTRAS_STEREO_KEYFRAME_H_

#include <cstddef>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {
class StereoKeyframeInserter {
 public:
  explicit StereoKeyframeInserter(
      Camera camera,
      std::shared_ptr<const StereoModelContext> raw_context = {});

  static bool ShouldInsert(size_t tracked_near, size_t added_near);
  size_t CountNear(const std::vector<Observation>& observations,
                   size_t begin = 0) const;

 private:
  Camera camera_;
  std::shared_ptr<const StereoModelContext> raw_context_;
  double near_depth_;
};
}  // namespace keyframe

#endif  // VSLAM_EXTRAS_STEREO_KEYFRAME_H_
