#ifndef TIGER_VSLAM_ROSBAG_STEREO_INPUT_H_
#define TIGER_VSLAM_ROSBAG_STEREO_INPUT_H_

#include "tiger_vslam/euroc.h"

namespace keyframe {
StereoSequence OpenStereoBag(const std::filesystem::path& bag,
                             const std::string& left_topic,
                             const std::string& right_topic,
                             int64_t sync_tolerance_ns,
                             const StereoRigCalibration& calibration);
}  // namespace keyframe

#endif
