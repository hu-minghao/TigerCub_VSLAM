#include "extras/vslam_keyframe_localization/frame_tracker.h"

#include <algorithm>
#include <stdexcept>
#include <unordered_set>

#include "extras/vslam_keyframe_localization/stereo_pipeline_config.h"

namespace keyframe {
FrameTracker::FrameTracker(
    Camera camera, const StereoConfig& config,
    FeatureParallelExecutor* parallel,
    std::shared_ptr<const StereoModelContext> raw_context,
    std::shared_ptr<const StereoFactorFactory> factory)
    : config_(ValidateStereoPipelineConfig(config)),
      factory_(std::move(factory)),
      frontend_(camera, config.photometric_stereo, parallel, raw_context),
      optimizer_(camera, factory_, config_.tracking_budget),
      anchors_(camera, parallel, raw_context),
      local_map_(camera, raw_context, factory_, config_.tracking_budget) {
  const bool raw = config_.image_mode == StereoImageMode::kRawModel;
  if (!factory_ || !factory_->geometry() || !factory_->noise() ||
      raw != bool(raw_context) ||
      raw != (factory_->kind() == StereoFactorKind::kModelPixel) ||
      (raw && raw_context != factory_->geometry()->workingModel()))
    throw std::invalid_argument("Inconsistent FrameTracker production context");
}
FrameTrackingOutput FrameTracker::Process(
    const TrackingFrameInput& input,
    std::shared_ptr<const LocalMapSnapshot> snapshot,
    const FrameTrackingCallbacks& callbacks, FrontendTelemetry& telemetry) {
  if (!snapshot) throw std::invalid_argument("Missing tracking snapshot");
  const auto& budget = config_.tracking_budget;
  TrackingWorkStatistics work;
  work.snapshot_frames = snapshot->statistics().frames_retained;
  work.quality_ranked_frames = snapshot->statistics().quality_ranked_frames;
  work.snapshot_points = snapshot->statistics().points_retained;
  work.snapshot_observations = snapshot->statistics().observations_retained;
  work.truncated = snapshot->statistics().truncated;
  work.observations_dropped = snapshot->statistics().observations_dropped;
  auto deadline = callbacks.deadline;
  if (budget.soft_time_ms <= 0)
    deadline.reset();
  else if (!deadline)
    deadline = MakeFrontendDeadline(std::chrono::steady_clock::now(),
                                    budget.soft_time_ms);
  const auto expired = [&] {
    const bool late = deadline && std::chrono::steady_clock::now() >= *deadline;
    work.soft_time_exceeded |= late;
    return late;
  };
  using Stage = FrontendStage;
  const int id = input.id;
  StereoLkPyramids local_stereo_flow(input.images);
  auto& stereo_flow =
      input.stereo_flow ? *input.stereo_flow : local_stereo_flow;
  const auto& images = stereo_flow.images();
  const auto& previous = input.previous;
  const bool raw = config_.image_mode == StereoImageMode::kRawModel;
  if (id > 0 && !callbacks.prepare)
    throw std::invalid_argument("FrameTracker requires prepare callback");
  FrameTrackingOutput output;
  auto& frame = output.tracking.frame;
  auto& diagnostics = output.diagnostics;
  frame.id = id;
  frame.timestamp = input.timestamp;
  std::vector<ObservationGroupId> cohort;
  std::unique_ptr<StereoTemporalCycle> temporal_cycle;
  const auto measure = [&telemetry](Stage stage, auto&& callable) {
    return telemetry.Measure(stage, std::forward<decltype(callable)>(callable));
  };
  const auto limit = [&](StereoFrame& target) {
    if (target.observations.size() >
        static_cast<size_t>(budget.max_observations)) {
      work.observations_dropped +=
          target.observations.size() - budget.max_observations;
      target.observations.resize(budget.max_observations);
      work.truncated = true;
    }
  };
  const auto describe = [&](bool success,
                            const std::string& reason = std::string{}) {
    auto result = DescribeTrackingWithPointLookup(
        frame, cohort, [&](int point) { return snapshot->Point(point); },
        *factory_, success, false, reason);
    result.map_version = snapshot->token().revision;
    result.geometry_generation = snapshot->token().geometry_generation;
    result.reference_timestamp = snapshot->token().reference_timestamp;
    result.source_token = snapshot->token();
    expired();
    result.work = work;
    if (id == 0)
      result.state = TrackingState::kInitializing;
    else if (result.pose_valid && (work.truncated || work.soft_time_exceeded)) {
      result.state = TrackingState::kDegraded;
      if (!result.reason.empty()) result.reason += "; ";
      result.reason += work.soft_time_exceeded
                           ? "frontend soft deadline exceeded"
                           : "tracking budget truncated";
    }
    return result;
  };
  const auto stamp = [&](StereoFrame& target) {
    limit(target);
    if (callbacks.prepare) callbacks.prepare(target);
  };
  const auto gain = [raw](double previous_exposure, double current_exposure) {
    return raw && previous_exposure > 0 && current_exposure > 0
               ? previous_exposure / current_exposure
               : 1.;
  };
  if (id > 0) {
    const auto* previous_frame =
        snapshot->FindFrame(snapshot->token().reference_frame);
    if (!previous_frame) {
      output.failure = FrameTrackingFailure::kTrackingAndRecovery;
      output.error = "Missing previous tracking frame";
      output.tracking = describe(false, output.error);
      return output;
    }
    const auto& last = *previous_frame;
    const size_t bounded = std::min(
        last.observations.size(), static_cast<size_t>(budget.max_observations));
    const bool from_bootstrap = last.id == 0 && !raw && !config_.features &&
                                config_.realtime_priority.value_or(false);
    const auto feature_target =
        static_cast<size_t>(EffectiveFeatureTarget(config_));
    const size_t count =
        from_bootstrap ? std::min(bounded, feature_target) : bounded;
    std::vector<Observation> previous_observations(
        last.observations.begin(), last.observations.begin() + count);
    if (bounded < last.observations.size()) {
      work.observations_dropped += last.observations.size() - bounded;
      work.truncated = true;
    }
    if (config_.stereo_temporal_cycle)
      temporal_cycle = std::make_unique<StereoTemporalCycle>(
          previous.right, images.right, previous_observations, raw,
          gain(previous.right_exposure_seconds, images.right_exposure_seconds));
    frame.pose = last.pose;
    if (const auto* older = snapshot->FindFrame(last.id - 1))
      frame.pose = Compose(Compose(last.pose, Inverse(older->pose)), last.pose);
    frame.observations = measure(Stage::kOpticalFlow, [&] {
      return frontend_.Track(
          previous.left, images.left, previous_observations,
          gain(previous.left_exposure_seconds, images.left_exposure_seconds));
    });
    measure(Stage::kStereo, [&] {
      frontend_.MatchStereo(stereo_flow, frame.observations,
                            !config_.anchor_tracking);
    });
    if (temporal_cycle)
      measure(Stage::kTemporalCycle,
              [&] { temporal_cycle->Filter(frame.observations); });
    stamp(frame);
    if (callbacks.capture_candidates)
      diagnostics.candidates = frame.observations;
    if (!measure(Stage::kPose, [&] {
          cohort = CaptureTrackingCohort(frame);
          return optimizer_.TrackWithPointLookup(
              frame, [&](int point) { return snapshot->Point(point); },
              &diagnostics.pose);
        })) {
      if (!measure(Stage::kRelocalization, [&] {
            return relocalizer_.Recover(images.left, frame, *snapshot,
                                        optimizer_, stamp,
                                        budget.max_recovery_entries);
          })) {
        output.failure = FrameTrackingFailure::kTrackingAndRecovery;
        output.error =
            "Tracking and relocalization failed at frame " + std::to_string(id);
        output.tracking = describe(false, output.error);
        return output;
      }
      measure(Stage::kMapUpdate, [&] {
        if (callbacks.canonicalize_recovery)
          callbacks.canonicalize_recovery(frame);
      });
      measure(Stage::kStereo,
              [&] { frontend_.MatchStereo(stereo_flow, frame.observations); });
      if (temporal_cycle)
        measure(Stage::kTemporalCycle, [&] {
          if (raw)
            temporal_cycle->FilterRecovered(frame.observations);
          else
            temporal_cycle->Filter(frame.observations);
        });
      stamp(frame);
      if (callbacks.capture_candidates)
        diagnostics.candidates = frame.observations;
      if (!measure(Stage::kPose, [&] {
            cohort = CaptureTrackingCohort(frame);
            return optimizer_.TrackWithPointLookup(
                frame, [&](int point) { return snapshot->Point(point); },
                &diagnostics.pose);
          })) {
        output.failure = FrameTrackingFailure::kRecoveryStereo;
        output.error = "Stereo recovery validation failed";
        output.tracking = describe(false, output.error);
        return output;
      }
    }
  }
  if (id > 0 && config_.anchor_tracking && !expired()) {
    const auto original = frame;
    const auto original_diagnostics = diagnostics.pose;
    const auto original_cohort = cohort;
    measure(Stage::kAnchor, [&] {
      anchors_.Refine(images.left, frame, *snapshot, &work.skipped_hosts);
    });
    measure(Stage::kStereo,
            [&] { frontend_.MatchStereo(stereo_flow, frame.observations); });
    if (temporal_cycle)
      measure(Stage::kTemporalCycle,
              [&] { temporal_cycle->Filter(frame.observations); });
    stamp(frame);
    if (!measure(Stage::kPose, [&] {
          cohort = CaptureTrackingCohort(frame);
          const auto lookup = [&](int point) { return snapshot->Point(point); };
          return *config_.realtime_priority
                     ? optimizer_.RefineTrackedWithPointLookup(
                           frame, lookup, &diagnostics.pose)
                     : optimizer_.TrackWithPointLookup(frame, lookup,
                                                       &diagnostics.pose);
        })) {
      frame = original;
      diagnostics.pose = original_diagnostics;
      cohort = original_cohort;
    }
  }
  if (config_.local_map_tracking && id > 0 && !expired())
    output.local_map_observations += measure(Stage::kLocalMap, [&] {
      return local_map_.Refine(images, frame, *snapshot, frontend_, optimizer_,
                               stamp, &work);
    });
  stamp(frame);
  if (callbacks.capture_candidates) diagnostics.accepted = frame.observations;

  // DescribeTracking copies the final frame before assignment replaces storage.
  auto result = describe(id > 0);
  if (id == 0) result.state = TrackingState::kInitializing;
  diagnostics.tracking_state = result.state;
  diagnostics.tracking_quality = result.quality;
  diagnostics.relocalized = result.relocalized;
  diagnostics.tracking_reason = result.reason;
  output.tracking = std::move(result);
  if (temporal_cycle) output.cycle_statistics = temporal_cycle->statistics();
  return output;
}
SnapshotRequirements FrameTracker::Requirements(
    const TrackingBudget& budget) const {
  auto requirements = anchors_.Requirements(budget.max_frames);
  auto recovery = relocalizer_.Requirements(budget.max_recovery_entries,
                                            budget.max_observations);
  requirements.host_frames.insert(requirements.host_frames.end(),
                                  recovery.host_frames.begin(),
                                  recovery.host_frames.end());
  requirements.point_ids = std::move(recovery.point_ids);
  auto local = local_map_.Requirements(budget.max_frames);
  requirements.host_frames.insert(requirements.host_frames.end(),
                                  local.host_frames.begin(),
                                  local.host_frames.end());
  std::unordered_set<int> hosts;
  auto& ids = requirements.host_frames;
  ids.erase(std::remove_if(ids.begin(), ids.end(),
                           [&](int id) { return !hosts.insert(id).second; }),
            ids.end());
  return requirements;
}
void FrameTracker::RememberTrackingCaches(const StereoImages& images,
                                          const StereoFrame& frame,
                                          FrontendTelemetry& telemetry) {
  if (config_.anchor_tracking)
    telemetry.Measure(FrontendStage::kPatchCache,
                      [&] { anchors_.Remember(images.left, frame); });
  if (config_.local_map_tracking)
    telemetry.Measure(FrontendStage::kLocalMap,
                      [&] { local_map_.Remember(images.left, frame); });
}
void FrameTracker::RememberRelocalizer(const StereoImages& images,
                                       const StereoFrame& frame,
                                       FrontendTelemetry& telemetry) {
  if (frame.keyframe)
    telemetry.Measure(FrontendStage::kRelocalizerIndex,
                      [&] { relocalizer_.Remember(images.left, frame); });
}
int FrameTracker::RefineReplayMap(const StereoImages& images,
                                  StereoFrame& frame,
                                  const std::vector<StereoFrame>& history,
                                  const std::vector<Landmark>& points) {
  const int added = local_map_.Refine(images, frame, history, points);
  local_map_.Remember(images.left, frame);
  return added;
}
}  // namespace keyframe
