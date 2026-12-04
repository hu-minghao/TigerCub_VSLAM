#ifndef TIGER_VSLAM_STEREO_ARCHIVE_H_
#define TIGER_VSLAM_STEREO_ARCHIVE_H_
#include "tiger_vslam/euroc.h"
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
