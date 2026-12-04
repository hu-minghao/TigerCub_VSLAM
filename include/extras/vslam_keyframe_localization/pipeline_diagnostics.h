#ifndef VSLAM_KEYFRAME_PIPELINE_DIAGNOSTICS_H_
#define VSLAM_KEYFRAME_PIPELINE_DIAGNOSTICS_H_
#include <chrono>
#include <filesystem>
#include <fstream>
#include <optional>

#include "extras/vslam_keyframe_localization/tracking_result.h"
namespace keyframe {
// Optional scalar-only evidence. No estimator or observation ownership.
class PipelineDiagnostics {
 public:
  using Clock = std::chrono::steady_clock;
  PipelineDiagnostics(const std::filesystem::path& output,
                      const Matrix3& rectification, Clock::time_point origin);
  void BeginFrame(Clock::time_point started, double before_frame_wait_ms);
  void Record(const TrackingResult& result);
  void CaptureStage(const std::string& stage, bool operation_enabled,
                    const std::vector<StereoFrame>& frames,
                    const std::vector<Landmark>& points, SessionId session,
                    const StereoObservationGeometry& geometry,
                    const ObservationNoise& noise) const;

 private:
  std::filesystem::path output_;
  Matrix3 rectification_;
  Clock::time_point origin_, frame_started_;
  std::optional<Clock::time_point> previous_publication_;
  double before_frame_wait_ms_ = 0;
  std::ofstream csv_, tum_, publication_;
};
}  // namespace keyframe
#endif
