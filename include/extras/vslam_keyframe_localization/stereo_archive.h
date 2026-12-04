#ifndef VSLAM_EXTRAS_STEREO_ARCHIVE_H_
#define VSLAM_EXTRAS_STEREO_ARCHIVE_H_
#include "extras/vslam_keyframe_localization/euroc.h"
namespace keyframe {
struct StereoArchive {
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  std::vector<int> keyframes;
};
void SaveStereoArchive(const std::filesystem::path& path,
                       const std::vector<StereoFrame>& frames,
                       const std::vector<Landmark>& points);
StereoArchive LoadStereoArchive(const std::filesystem::path& path);
}  // namespace keyframe
#endif
