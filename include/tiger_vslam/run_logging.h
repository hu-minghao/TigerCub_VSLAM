#ifndef TIGER_VSLAM_RUN_LOGGING_H_
#define TIGER_VSLAM_RUN_LOGGING_H_

#include <string>

#include "tiger_vslam/stereo.h"

namespace keyframe {
enum class LogLevel { kDebug, kInfo, kWarning, kError, kOff };
inline constexpr int kDefaultPoseInterval = 20;

LogLevel ParseLogLevel(const std::string& level);
void RunLoggedStereo(const StereoSequence* sequence,
                     const std::filesystem::path& euroc_dataset,
                     const std::filesystem::path& output,
                     const StereoConfig& config, LogLevel log_level,
                     int pose_every = kDefaultPoseInterval,
                     PipelineHooks hooks = {});
}  // namespace keyframe

#endif
