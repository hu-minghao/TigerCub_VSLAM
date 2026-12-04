#ifndef TIGER_VSLAM_STEREO_SUPPORT_H_
#define TIGER_VSLAM_STEREO_SUPPORT_H_

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <vector>

#include "tiger_vslam/euroc.h"

namespace keyframe {
class StereoSupportLog {
 public:
  StereoSupportLog(const Camera& camera, const std::filesystem::path& csv_path);

  void Record(const StereoFrame& frame, const std::vector<Landmark>& points,
              size_t pre_add_count, int frames_since_keyframe, bool due_gap,
              bool due_low_count, bool due_near = false);

 private:
  Camera camera_;
  double near_depth_;
  std::ofstream output_;
};
}  // namespace keyframe

#endif  // TIGER_VSLAM_STEREO_SUPPORT_H_
