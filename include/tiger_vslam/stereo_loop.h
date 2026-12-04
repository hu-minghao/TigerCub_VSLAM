#ifndef TIGER_VSLAM_STEREO_LOOP_H_
#define TIGER_VSLAM_STEREO_LOOP_H_

#include "tiger_vslam/euroc.h"

namespace keyframe {
class HistoricalLoopMatcher {
 public:
  explicit HistoricalLoopMatcher(Camera camera) : camera_(camera) {}
  bool Verify(const cv::Mat& historical_image, const StereoImages& images,
              const StereoFrame& historical, const StereoFrame& current,
              const std::vector<Landmark>& points, StereoFrame& proposal) const;

 private:
  Camera camera_;
};
}  // namespace keyframe
#endif
