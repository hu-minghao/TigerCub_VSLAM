#ifndef TIGER_VSLAM_FEATURE_HISTORY_H_
#define TIGER_VSLAM_FEATURE_HISTORY_H_

#include <deque>
#include <unordered_map>

#include "tiger_vslam/stereo.h"

namespace keyframe {

enum class FeatureState { kTracked, kNew, kRejected, kLost };
struct RuntimeFeature {
  int id = -1;
  cv::Point2f pixel, right;
  bool stereo = false;
  double age_seconds = 0;
  FeatureState state = FeatureState::kTracked;
  std::vector<cv::Point2f> tail;
};

class FeatureHistory {
 public:
  std::vector<RuntimeFeature> Update(const StereoFrame& frame,
                                     const FrameDiagnostics& diagnostics);

 private:
  struct Track {
    int frame = -1;
    int64_t first = 0;
    std::deque<cv::Point2f> tail;
  };
  std::unordered_map<int, Track> tracks_;
};
}  // namespace keyframe
#endif
