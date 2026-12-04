#ifndef TIGER_VSLAM_EUROC_LONG_TERM_PIPELINE_H_
#define TIGER_VSLAM_EUROC_LONG_TERM_PIPELINE_H_

#include <filesystem>
#include <memory>
#include <vector>

#include "tiger_vslam/euroc.h"
#include "tiger_vslam/observation_contract.h"
#include "tiger_vslam/trajectory_output.h"

namespace keyframe {
struct PipelineHooks;
class StereoFactorFactory;
class StereoObservationGeometry;
class ObservationNoise;
void ProcessLongTermLocalization(
    const StereoSequence& reader, const std::filesystem::path& output,
    const StereoConfig& config, const PipelineHooks& hooks,
    std::shared_ptr<const StereoObservationGeometry> geometry,
    std::shared_ptr<const ObservationNoise> noise,
    std::shared_ptr<const StereoFactorFactory> factory, SessionId session);
void FallbackToLongTerm(
    const StereoSequence& reader, const std::filesystem::path& output,
    const StereoConfig& config, const PipelineHooks& hooks,
    std::shared_ptr<const StereoObservationGeometry> geometry,
    std::shared_ptr<const ObservationNoise> noise,
    std::shared_ptr<const StereoFactorFactory> factory, SessionId session,
    StereoOptimizer& optimizer, std::vector<TrajectoryPoseRow> prior,
    int first_frame, int count);
}  // namespace keyframe
#endif  // TIGER_VSLAM_EUROC_LONG_TERM_PIPELINE_H_
