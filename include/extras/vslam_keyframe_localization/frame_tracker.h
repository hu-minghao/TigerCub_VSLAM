#ifndef VSLAM_KEYFRAME_FRAME_TRACKER_H_
#define VSLAM_KEYFRAME_FRAME_TRACKER_H_

#include <chrono>

#include "extras/vslam_keyframe_localization/frontend_telemetry.h"
#include "extras/vslam_keyframe_localization/local_map_snapshot.h"
#include "extras/vslam_keyframe_localization/runtime_data.h"
#include "extras/vslam_keyframe_localization/stereo_anchor.h"
#include "extras/vslam_keyframe_localization/stereo_local_map.h"
#include "extras/vslam_keyframe_localization/stereo_temporal_cycle.h"
#include "extras/vslam_keyframe_localization/tracking_result.h"

namespace keyframe {
struct TrackingFrameInput {
  int id;
  int64_t timestamp;
  const StereoImages& images;
  const StereoImages& previous;
  StereoLkPyramids* stereo_flow = nullptr;
};
struct FrameTrackingCallbacks {
  std::function<void(StereoFrame&)> prepare, canonicalize_recovery;
  bool capture_candidates = false;
  std::optional<std::chrono::steady_clock::time_point> deadline;
};
enum class FrameTrackingFailure {
  kNone,
  kTrackingAndRecovery,
  kRecoveryStereo
};
struct FrameTrackingOutput {
  TrackingResult tracking;
  FrameDiagnostics diagnostics;
  TemporalCycleStatistics cycle_statistics;
  int local_map_observations = 0;
  FrameTrackingFailure failure = FrameTrackingFailure::kNone;
  std::string error;
};
class FrameTracker {
 public:
  FrameTracker(Camera camera, const StereoConfig& config,
               FeatureParallelExecutor* parallel,
               std::shared_ptr<const StereoModelContext> raw_context,
               std::shared_ptr<const StereoFactorFactory> factory);
  FrameTrackingOutput Process(const TrackingFrameInput& input,
                              std::shared_ptr<const LocalMapSnapshot> snapshot,
                              const FrameTrackingCallbacks& callbacks,
                              FrontendTelemetry& telemetry);
  SnapshotRequirements Requirements(const TrackingBudget& budget) const;
  void RememberTrackingCaches(const StereoImages& images,
                              const StereoFrame& frame,
                              FrontendTelemetry& telemetry);
  void RememberRelocalizer(const StereoImages& images, const StereoFrame& frame,
                           FrontendTelemetry& telemetry);
  int RefineReplayMap(const StereoImages& images, StereoFrame& frame,
                      const std::vector<StereoFrame>& history,
                      const std::vector<Landmark>& points);
  StereoFrontend& frontend() { return frontend_; }
  StereoOptimizer& optimizer() { return optimizer_; }
  Relocalizer& relocalizer() { return relocalizer_; }

 private:
  StereoConfig config_;
  std::shared_ptr<const StereoFactorFactory> factory_;
  StereoFrontend frontend_;
  StereoOptimizer optimizer_;
  AnchorPatchTracker anchors_;
  RecentMapTracker local_map_;
  Relocalizer relocalizer_;
};
}  // namespace keyframe
#endif
