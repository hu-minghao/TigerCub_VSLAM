#ifndef VSLAM_KEYFRAME_EUROC_LONG_TERM_PIPELINE_H_
#define VSLAM_KEYFRAME_EUROC_LONG_TERM_PIPELINE_H_

#include <filesystem>
#include <memory>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/observation_contract.h"
#include "extras/vslam_keyframe_localization/trajectory_output.h"

namespace keyframe {
struct PipelineHooks;
class StereoFactorFactory;
class StereoObservationGeometry;
class ObservationNoise;
void ProcessLongTermLocalization(
    EurocReader& reader, const std::filesystem::path& output,
    const StereoConfig& config, const PipelineHooks& hooks,
    std::shared_ptr<const StereoObservationGeometry> geometry,
    std::shared_ptr<const ObservationNoise> noise,
    std::shared_ptr<const StereoFactorFactory> factory, SessionId session);
void FallbackToLongTerm(
    EurocReader& reader, const std::filesystem::path& output,
    const StereoConfig& config, const PipelineHooks& hooks,
    std::shared_ptr<const StereoObservationGeometry> geometry,
    std::shared_ptr<const ObservationNoise> noise,
    std::shared_ptr<const StereoFactorFactory> factory, SessionId session,
    StereoOptimizer& optimizer, std::vector<TrajectoryPoseRow> prior,
    int first_frame, int count);
}  // namespace keyframe
#endif  // VSLAM_KEYFRAME_EUROC_LONG_TERM_PIPELINE_H_
