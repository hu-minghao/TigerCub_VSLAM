#ifndef TIGER_VSLAM_STEREO_INPUT_H_
#define TIGER_VSLAM_STEREO_INPUT_H_

#include "tiger_vslam/euroc.h"

namespace keyframe {
StereoRigCalibration LoadStereoCalibration(const std::filesystem::path& yaml);

struct StereoFolderInput {
  std::filesystem::path left, right, timestamps;
  double fps = 0;
};

StereoSequence OpenStereoFolders(const StereoFolderInput& input,
                                 const StereoRigCalibration& calibration);
}  // namespace keyframe

#endif
