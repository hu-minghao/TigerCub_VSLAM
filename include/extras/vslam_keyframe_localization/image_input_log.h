#ifndef VSLAM_EXTRAS_IMAGE_INPUT_LOG_H_
#define VSLAM_EXTRAS_IMAGE_INPUT_LOG_H_

#include <filesystem>
#include <fstream>

#include "extras/vslam_keyframe_localization/stereo_image_prefetch.h"

namespace keyframe {
// Main-thread-only diagnostics. The input must outlive this log. Finish stops
// the worker before writing its final counters; unwinding does the same on a
// best-effort basis without masking the original processing exception.
class ImageInputLog {
 public:
  ImageInputLog(const std::filesystem::path& output, bool profile,
                StereoImageMode image_mode, int first_frame, int end_frame,
                StereoImagePrefetcher& input);
  ~ImageInputLog() noexcept;
  void Record(const PreparedStereoImages& prepared);
  void Finish();

 private:
  const std::filesystem::path output_;
  const StereoImageMode image_mode_;
  const int first_frame_, end_frame_;
  StereoImagePrefetcher& input_;
  std::ofstream csv_;
  bool finished_ = false;
};
}  // namespace keyframe
#endif  // VSLAM_EXTRAS_IMAGE_INPUT_LOG_H_
