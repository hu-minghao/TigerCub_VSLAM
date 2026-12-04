#ifndef VSLAM_EXTRAS_STEREO_PIPELINE_CONFIG_H_
#define VSLAM_EXTRAS_STEREO_PIPELINE_CONFIG_H_

#include <chrono>
#include <optional>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {

// A disabled budget has no deadline; finite large budgets saturate safely.
std::optional<std::chrono::steady_clock::time_point> MakeFrontendDeadline(
    std::chrono::steady_clock::time_point started, double soft_time_ms);
inline bool IsLiveStereoMapping(const StereoConfig& config) {
  return config.map_input.empty() && config.long_term_map_input.empty();
}
StereoConfig ValidateStereoPipelineConfig(const StereoConfig& requested);
int EffectiveFeatureTarget(const StereoConfig& config);

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_STEREO_PIPELINE_CONFIG_H_
