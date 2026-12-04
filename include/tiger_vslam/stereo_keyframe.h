#ifndef TIGER_VSLAM_STEREO_KEYFRAME_H_
#define TIGER_VSLAM_STEREO_KEYFRAME_H_

#include <cstddef>
#include <vector>

#include "tiger_vslam/euroc.h"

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

#endif  // TIGER_VSLAM_STEREO_KEYFRAME_H_
