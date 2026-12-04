#ifndef VSLAM_EXTRAS_EUROC_PIPELINE_FINISH_H_
#define VSLAM_EXTRAS_EUROC_PIPELINE_FINISH_H_
#include <chrono>

#include "extras/vslam_keyframe_localization/async_loop_session.h"
#include "extras/vslam_keyframe_localization/frontend_telemetry.h"
#include "extras/vslam_keyframe_localization/keyframe_lifecycle.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/observation_contract.h"
#include "extras/vslam_keyframe_localization/online_odometry.h"
#include "extras/vslam_keyframe_localization/pipeline_diagnostics.h"
#include "extras/vslam_keyframe_localization/stereo_run_summary.h"
namespace keyframe {
class LocalBaController;
struct PipelineHooks;
struct EurocPipelineFinishContext {
  const std::filesystem::path& dataset;
  const std::filesystem::path& output;
  const StereoConfig& config;
  const PipelineHooks& hooks;
  EurocReader& reader;
  StereoOptimizer& optimizer;
  LocalMappingBackend& backend;
  Relocalizer& relocalizer;
  LocalBaController* local_ba = nullptr;
  KeyframeLifecycleStatistics keyframe_lifecycle;
  AsyncLoopSession* async_session;
  OnlineOdometryLog* online_log;
  FrontendTelemetry& telemetry;
  std::chrono::steady_clock::time_point started;
  double frontend_finished_ms;
  int count;
  int local_map_observations;
  const TemporalCycleStatistics& cycle_stats;
  const AsyncLoopSession::EventHandler& async_event_handler;
  std::shared_ptr<const StereoObservationGeometry> geometry;
  SessionId session;
  std::shared_ptr<const ObservationNoise> noise;
  PipelineDiagnostics* diagnostics = nullptr;
};
void FinishEurocPipeline(const EurocPipelineFinishContext& context);
}  // namespace keyframe
#endif
