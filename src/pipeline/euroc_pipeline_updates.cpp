#include "extras/vslam_keyframe_localization/euroc_pipeline_updates.h"

#include <algorithm>

#include "extras/vslam_keyframe_localization/cross_keyframe_landmarks.h"
#include "extras/vslam_keyframe_localization/local_ba_controller.h"
#include "extras/vslam_keyframe_localization/local_multiview_refinement.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"
#include "extras/vslam_keyframe_localization/stereo_triangulation.h"

namespace keyframe {
void RefreshBackendLoad(LocalMappingBackend& backend,
                        LocalBaController* local_ba, const StereoConfig& config,
                        FrontendTelemetry& telemetry, int frame,
                        const char* sample) {
  BackendLoadFeedback feedback;
  feedback.frame = frame;
  if (local_ba && local_ba->background()) {
    feedback.mode = BackendOptimizationMode::kBackground;
    feedback.worker = local_ba->Load();
  } else {
    feedback.mode = config.bundle_adjustment
                        ? BackendOptimizationMode::kSynchronous
                        : BackendOptimizationMode::kDisabled;
  }
  feedback.refreshed_at = std::chrono::steady_clock::now();
  backend.UpdateOptimizationLoad(std::move(feedback));
  telemetry.RecordBackendLoad(frame, sample, backend.CurrentToken(),
                              backend.Resources());
}
void RefreshBackendLoad(const EurocPipelineUpdates& c, int frame,
                        const char* sample) {
  RefreshBackendLoad(c.backend, c.local_ba, c.config, c.telemetry, frame,
                     sample);
}
bool SynchronizePointAliases(LocalMapWriteView map,
                             const StereoMapFusion& fusion) {
  if (!fusion.HasAliases()) return false;
  bool changed = false;
  for (size_t i = 0; i < map.points.size(); ++i) {
    const int canonical = fusion.Representative(static_cast<int>(i));
    if (map.points[i].position != map.points.at(canonical).position) {
      changed = true;
      break;
    }
  }
  if (changed) fusion.Synchronize(map.points);
  return changed;
}
std::shared_ptr<const LocalMapSnapshot> CaptureTrackingSnapshot(
    const EurocPipelineUpdates& c) {
  return c.telemetry.Measure(FrontendStage::kSnapshot, [&] {
    return c.backend.CaptureSnapshot(
        c.tracker.Requirements(c.config.tracking_budget),
        c.config.tracking_budget);
  });
}

}  // namespace keyframe
