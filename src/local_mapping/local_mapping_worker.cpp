#include "extras/vslam_keyframe_localization/local_mapping_worker.h"

#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/bundle_worker.h"
#include "extras/vslam_keyframe_localization/cross_keyframe_landmarks.h"
#include "extras/vslam_keyframe_localization/euroc_pipeline_updates.h"
#include "extras/vslam_keyframe_localization/keyframe_event_stream.h"
#include "extras/vslam_keyframe_localization/keyframe_lifecycle.h"
#include "extras/vslam_keyframe_localization/keyframe_observation_archive.h"
#include "extras/vslam_keyframe_localization/local_ba_controller.h"
#include "extras/vslam_keyframe_localization/local_ba_scheduler.h"
#include "extras/vslam_keyframe_localization/local_map_snapshot.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/local_multiview_refinement.h"
#include "extras/vslam_keyframe_localization/online_odometry.h"
#include "extras/vslam_keyframe_localization/runtime_cancellation.h"
#include "extras/vslam_keyframe_localization/stereo_model_context.h"
#include "extras/vslam_keyframe_localization/stereo_pipeline_config.h"
#include "extras/vslam_keyframe_localization/stereo_triangulation.h"

namespace keyframe {
LocalMappingWorker::LocalMappingWorker(
    Camera camera, const StereoConfig& config, SessionId session,
    std::shared_ptr<const StereoFactorFactory> factory,
    std::filesystem::path output, LocalMappingWorkerMode mode,
    EurocReader* reader, std::filesystem::path dataset, PipelineHooks hooks,
    Relocalizer* relocalizer, FrontendTelemetry* telemetry)
    : mode_(mode),
      camera_(camera),
      config_(config),
      session_(session),
      factory_(std::move(factory)),
      output_(std::move(output)),
      reader_(reader),
      dataset_(std::move(dataset)),
      hooks_(std::move(hooks)),
      relocalizer_(relocalizer),
      telemetry_(telemetry),
      messages_(2) {
  if (mode_ == LocalMappingWorkerMode::kOwnerThread) {
    {
      std::lock_guard<std::mutex> lock(owner_mutex_);
      owner_ = std::this_thread::get_id();
    }
    Construct();
  } else {
    thread_ = std::thread([this] { Loop(); });
  }
}
LocalMappingWorker::~LocalMappingWorker() {
  if (mode_ == LocalMappingWorkerMode::kDedicatedThread && thread_.joinable()) {
    {
      std::lock_guard<std::mutex> lock(result_mutex_);
      results_closed_ = true;
    }
    result_space_.notify_all();
    Submit(ShutdownMessage{});
    messages_.Close();
    thread_.join();
  }
}

void LocalMappingWorker::Construct() {
  const bool loop_fusion = reader_ && IsLiveStereoMapping(config_);
  if (config_.reclaim_retired_payloads)
    retired_observation_archive_ =
        CreateKeyframeObservationArchive(output_ / "retired_keyframes");
  backend_ = std::make_unique<LocalMappingBackend>(camera_, config_, session_,
                                                   factory_, loop_fusion);
  local_ba_ =
      std::make_unique<LocalBaController>(camera_, config_, factory_, output_);
  if (config_.keyframe_lifecycle_evaluation)
    lifecycle_ = std::make_unique<KeyframeLifecycleEvaluator>(
        output_, static_cast<size_t>(std::max(0, config_.ba_window)),
        config_.local_ba_budget.fixed_frames,
        static_cast<size_t>(config_.tracking_budget.max_observations), 64, 8,
        camera_.baseline > 0 ? camera_.baseline : .05,
        config_.keyframe_lifecycle_apply_tracking &&
            !config_.keyframe_lifecycle_apply_local_ba);
  if (loop_fusion) {
    if (!relocalizer_)
      throw std::invalid_argument("Async loop closure requires relocalizer");
    async_session_ = std::make_unique<AsyncLoopSession>(
        camera_, config_, dataset_, output_, config_.profile_frontend,
        reader_->rectification());
  }
}

void LocalMappingWorker::CheckOwner() const {
  std::thread::id owner;
  {
    std::lock_guard<std::mutex> lock(owner_mutex_);
    owner = owner_;
  }
  if (std::this_thread::get_id() != owner)
    throw std::logic_error("Local mapping worker accessed off owner thread");
}

void LocalMappingWorker::PushResult(LocalMappingResult result) {
  {
    std::unique_lock<std::mutex> lock(result_mutex_);
    result_space_.wait(lock, [&] {
      return results_closed_ || results_.size() < result_capacity_;
    });
    if (results_closed_) return;
    results_.push_back(std::move(result));
  }
  result_ready_.notify_all();
}

LocalMappingSubmit LocalMappingWorker::Submit(LocalMappingMessage message) {
  if (mode_ != LocalMappingWorkerMode::kDedicatedThread)
    throw std::logic_error(
        "Local mapping messages require the dedicated-thread mode");
  return messages_.TryPush(std::move(message));
}

std::optional<LocalMappingResult> LocalMappingWorker::TryTakeResult() {
  if (mode_ != LocalMappingWorkerMode::kDedicatedThread)
    throw std::logic_error(
        "Local mapping results require the dedicated-thread mode");
  std::lock_guard<std::mutex> lock(result_mutex_);
  if (results_.empty()) return std::nullopt;
  auto result = std::move(results_.front());
  results_.pop_front();
  result_space_.notify_one();
  return result;
}

std::optional<LocalMappingResult> LocalMappingWorker::WaitResult() {
  if (mode_ != LocalMappingWorkerMode::kDedicatedThread)
    throw std::logic_error(
        "Local mapping results require the dedicated-thread mode");
  std::unique_lock<std::mutex> lock(result_mutex_);
  result_ready_.wait(lock, [&] { return stopped_ || !results_.empty(); });
  if (results_.empty()) return std::nullopt;
  auto result = std::move(results_.front());
  results_.pop_front();
  result_space_.notify_one();
  return result;
}

size_t LocalMappingWorker::ResultQueueSize() const {
  std::lock_guard<std::mutex> lock(result_mutex_);
  return results_.size();
}

void LocalMappingWorker::OpenKeyframeEvents(
    const std::filesystem::path& output,
    std::function<void(const KeyframeEvent&)> consumer) {
  CheckOwner();
  keyframe_events_ = std::make_unique<KeyframeEventStream>(*backend_, output,
                                                           std::move(consumer));
}

KeyframeEventStream* LocalMappingWorker::keyframe_events() {
  CheckOwner();
  return keyframe_events_.get();
}

void LocalMappingWorker::Run(
    const std::function<void(LocalMappingBackend&)>& operation) {
  if (mode_ == LocalMappingWorkerMode::kOwnerThread) {
    CheckOwner();
    operation(*backend_);
    return;
  }
  if (Submit(RunMessage{operation}) != LocalMappingSubmit::kAccepted)
    throw std::runtime_error("Local mapping worker is not accepting work");
  const auto result = WaitResult();
  if (!result) throw std::runtime_error("Local mapping worker stopped");
  if (std::holds_alternative<CancelledResult>(*result)) throw Cancelled{};
  if (const auto* failure = std::get_if<FailureResult>(&*result))
    failure->Rethrow();
  if (!std::holds_alternative<RunResult>(*result))
    throw std::logic_error("Unexpected local mapping result for Run");
}

void LocalMappingWorker::Loop() {
  {
    std::lock_guard<std::mutex> lock(owner_mutex_);
    owner_ = std::this_thread::get_id();
  }
  const auto cancel_pending = [&](const char* reason) {
    messages_.Close();
    try {
      if (keyframe_events_)
        keyframe_events_->CancelPending(reason);
      else if (backend_)
        backend_->CancelPending(reason);
    } catch (...) {
      // Preserve the original worker failure if cleanup also fails.
    }
  };
  try {
    Construct();
    PushResult(ReadyResult{
        backend_->CurrentToken(),
        backend_->CaptureSnapshot(SnapshotRequirements{}, TrackingBudget{})});
    const auto handle_proposal = [&](KeyframeProposal proposal) {
      auto admission = backend_->Admit(std::move(proposal));
      if (admission.stage != KeyframeStage::kAccepted || !admission.ticket) {
        PushResult(
            FailureResult{"keyframe admission rejected: " + admission.reason});
        return;
      }
      const auto& frame = backend_->Process(*admission.ticket);
      PushResult(CommitResult{frame.id, frame.keyframe, false,
                              backend_->CurrentToken()});
    };
    LocalMappingMessage message;
    while (messages_.WaitPop(message)) {
      bool stop = false;
      if (auto* m = std::get_if<InitializeMessage>(&message))
        handle_proposal(std::move(m->proposal));
      else if (auto* m = std::get_if<KeyframeMessage>(&message))
        handle_proposal(std::move(m->proposal));
      else if (auto* m = std::get_if<OrdinaryMessage>(&message)) {
        const auto& frame =
            backend_->CommitOrdinary(std::move(m->frame), m->source);
        PushResult(
            CommitResult{frame.id, false, false, backend_->CurrentToken()});
      } else if (auto* m = std::get_if<SnapshotMessage>(&message)) {
        const SnapshotRequirements requirements =
            m->requirements ? *m->requirements : SnapshotRequirements{};
        PushResult(SnapshotResult{backend_->CaptureSnapshot(
            requirements, m->budget, m->canonicalize)});
      } else if (auto* m = std::get_if<PrepareSnapshotMessage>(&message)) {
        if (m->wait_for_local_ba) local_ba_->WaitUntilIdle();
        if (m->drain_local_ba && local_ba_->background()) {
          const auto feedback = local_ba_->ApplyFeedback(*backend_);
          if (m->on_feedback) m->on_feedback(feedback);
        }
        local_ba_->Flush();
        const SnapshotRequirements requirements =
            m->requirements ? *m->requirements : SnapshotRequirements{};
        auto canonicalize = m->canonicalize;
        if (async_session_) {
          auto downstream = std::move(canonicalize);
          canonicalize = [this, downstream = std::move(downstream)](int point) {
            point = async_session_->fusion().Representative(point);
            return downstream ? downstream(point) : point;
          };
        }
        const auto map = backend_->Read();
        std::optional<StereoFrame> last_keyframe;
        if (!map.keyframes.empty())
          last_keyframe = map.frames[map.keyframes.back()];
        PushResult(SnapshotResult{
            backend_->CaptureSnapshot(requirements, m->budget, canonicalize),
            std::move(last_keyframe), backend_->Resources(), m->request_id});
      } else if (auto* m = std::get_if<CommitFrameMessage>(&message)) {
        if (telemetry_ && !m->commit) {
          const int frame =
              m->keyframe ? m->keyframe->frame.id : m->ordinary.id;
          RefreshBackendLoad(*backend_, local_ba_.get(), config_, *telemetry_,
                             frame, "before_admission");
        }
        if (local_ba_->background()) {
          const auto feedback = local_ba_->ApplyFeedback(*backend_);
          if (m->on_feedback) m->on_feedback(feedback);
        }
        const size_t old_before = backend_->OldSnapshotCommits();
        const size_t point_count_before = backend_->Read().points.size();
        int frame_id = -1;
        bool keyframe = false;
        bool committed = false;
        bool fell_back = false;
        StereoFrame committed_frame;
        MappingCorrection correction;
        if (m->commit) {
          const auto result = m->commit(*backend_);
          frame_id = result.frame.id;
          keyframe = result.frame.keyframe;
          committed_frame = result.frame;
          committed = true;
        } else if (m->keyframe) {
          auto admission = backend_->Admit(std::move(*m->keyframe), true);
          if (keyframe_events_) keyframe_events_->Flush();
          if (admission.stage == KeyframeStage::kAccepted && admission.ticket) {
            if (m->after_admission) m->after_admission();
            try {
              const auto& frame = backend_->Process(*admission.ticket);
              frame_id = frame.id;
              keyframe = true;
              committed_frame = frame;
              committed = true;
            } catch (const InsufficientKeyframeSupport&) {
              if (!m->fallback_eligible) throw;
              const auto& frame = backend_->CommitOrdinary(
                  std::move(m->ordinary), m->source, true);
              frame_id = frame.id;
              committed_frame = frame;
              fell_back = true;
              committed = true;
            }
            if (keyframe_events_) keyframe_events_->Flush();
          } else {
            PushResult(FailureResult{"keyframe admission rejected: " +
                                     admission.reason});
          }
        } else {
          const auto& frame =
              backend_->CommitOrdinary(std::move(m->ordinary), m->source, true);
          frame_id = frame.id;
          committed_frame = frame;
          committed = true;
          if (keyframe_events_) keyframe_events_->Flush();
        }
        if (committed) {
          const bool old_snapshot = backend_->OldSnapshotCommits() > old_before;
          std::vector<Landmark> points;
          if (m->capture_points) points = backend_->Read().points;
          if (m->after_commit) m->after_commit(*backend_);
          correction.epoch = global_epoch_;
          correction.applied = global_epoch_ != frame_start_epoch_;
          correction.global_loop_closures = last_async_pump_.applied;
          const auto map = backend_->Read();
          const auto& frames = map.frames;
          const auto& frame = frames.at(frame_id);
          const auto token = backend_->CurrentToken();
          const CameraPose odometry_pose = odometry_bridge_.Publish(
              frames, frame_id, token.geometry_generation);
          std::optional<OnlinePoseSample> online_pose;
          if (reader_)
            online_pose = MakeOnlinePoseSample(frame, odometry_pose,
                                               reader_->model()->bodyFromLeft(),
                                               token, correction.epoch);
          PushResult(CommitResult{
              frame_id, keyframe, old_snapshot, token,
              std::move(committed_frame), std::move(points), fell_back,
              correction, odometry_pose, keyframe ? last_enqueue_ms_ : 0,
              m->request_id, std::move(online_pose),
              CaptureTrajectoryPoseRow(frame), point_count_before,
              map.points.size(), map.keyframes.size()});
        }
      } else if (auto* m = std::get_if<BoundaryMessage>(&message)) {
        if (!telemetry_)
          throw std::logic_error("Boundary message requires telemetry");
        frame_start_epoch_ = global_epoch_;
        frame_start_id_ = m->frame;
        ApplyBoundary(m->frame, *telemetry_);
        PushResult(RunResult{});
      } else if (auto* m = std::get_if<AsyncFrameMessage>(&message)) {
        RecordAsyncFrontendFrame(m->frame, m->total_ms);
        PushResult(RunResult{});
      } else if (auto* m = std::get_if<ReadMapMessage>(&message)) {
        const auto map = backend_->Read();
        MapReadResult result;
        result.frame_count = map.frames.size();
        result.point_count = map.points.size();
        if (m->frames) result.frames = map.frames;
        if (m->points) result.points = map.points;
        if (m->landmark_display)
          result.landmark_display = backend_->SampleLandmarksForDisplay();
        if (m->keyframes) result.keyframes = map.keyframes;
        if (m->aliases) result.aliases = backend_->LocalLandmarkAliases();
        if (m->last_frame && !map.frames.empty())
          result.last_frame = map.frames.back();
        if (m->previous_keyframe && map.keyframes.size() > 1)
          result.previous_keyframe =
              map.frames[map.keyframes[map.keyframes.size() - 2]];
        result.request_id = m->request_id;
        PushResult(std::move(result));
      } else if (auto* m = std::get_if<RunMessage>(&message)) {
        m->operation(*backend_);
        PushResult(RunResult{});
      } else if (std::holds_alternative<DrainMessage>(message)) {
        const auto feedback = local_ba_->Drain(*backend_);
        if (telemetry_) {
          if (feedback.applied_previous) telemetry_->AddBundle(feedback.timing);
          telemetry_->RecordLocalBundle(
              backend_->CurrentToken().reference_frame, "drain", feedback);
        }
        if (keyframe_events_) keyframe_events_->Flush();
        PushResult(DrainedResult{});
      } else if (std::holds_alternative<ShutdownMessage>(message)) {
        PushResult(DrainedResult{});
        stop = true;
      }
      if (stop) break;
    }
  } catch (const Cancelled&) {
    cancel_pending("cancelled");
    PushResult(CancelledResult{});
  } catch (const std::exception& error) {
    cancel_pending(error.what());
    PushResult(FailureResult{error.what(), std::current_exception()});
  } catch (...) {
    cancel_pending("Non-standard local mapping worker exception");
    PushResult(FailureResult{"Non-standard local mapping worker exception"});
  }
  keyframe_events_.reset();
  lifecycle_.reset();
  async_session_.reset();
  local_ba_.reset();
  backend_.reset();
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    stopped_ = true;
  }
  result_ready_.notify_all();
}

LocalMappingBackend& LocalMappingWorker::backend() {
  CheckOwner();
  return *backend_;
}

LocalBaController& LocalMappingWorker::local_ba() {
  CheckOwner();
  return *local_ba_;
}

AsyncLoopSession* LocalMappingWorker::async_session() {
  CheckOwner();
  return async_session_.get();
}

AsyncLoopPumpResult LocalMappingWorker::ApplyBoundary(
    int frame, FrontendTelemetry& telemetry) {
  CheckOwner();
  AsyncLoopPumpResult pump;
  if (async_session_)
    ApplyOnlineCorrectionAtBoundary(
        odometry_bridge_, backend_->Read().frames,
        PreviousPublishedFrameIndex(frame), global_epoch_,
        [&]() -> std::optional<uint64_t> {
          pump = telemetry.Measure(FrontendStage::kMapUpdate, [&] {
            return async_session_->Pump(*backend_, *relocalizer_, hooks_.loop,
                                        hooks_.cancel_checkpoint, frame);
          });
          if (!pump.applied) return std::nullopt;
          return async_session_->epoch();
        });
  local_ba_->ApplyBoundary(*backend_, frame, telemetry);
  RefreshBackendLoad(*backend_, local_ba_.get(), config_, telemetry, frame,
                     "after_boundary");
  last_async_pump_ = pump;
  return pump;
}

void LocalMappingWorker::RecordAsyncFrontendFrame(int frame, double total_ms) {
  CheckOwner();
  if (async_session_)
    async_session_->RecordFrontendFrame(frame, total_ms, last_enqueue_ms_,
                                        last_async_pump_);
}

const KeyframeLifecycleStatistics&
LocalMappingWorker::keyframe_lifecycle_statistics() const {
  CheckOwner();
  static const KeyframeLifecycleStatistics empty;
  return lifecycle_ ? lifecycle_->statistics() : empty;
}
namespace {
void UpdateLandmarks(const EurocPipelineUpdates& c, const StereoImages& images,
                     int keyframe) {
  CrossKeyframeStatistics cross_stats, link_stats;
  size_t created = 0, linked = 0;
  if (c.config.cross_keyframe_association) {
    const auto token = c.backend.CurrentToken();
    const auto map = c.backend.Read();
    const auto links = c.cross_keyframe->ProposeLinks(
        images.left, map.frames.back(), map.frames, map.points, *c.factory);
    link_stats = c.cross_keyframe->link_statistics();
    if (!links.empty())
      linked = c.backend.CommitCrossKeyframeLinks(token, links);
  }
  if (c.config.cross_keyframe_landmarks) {
    const auto token = c.backend.CurrentToken();
    const auto map = c.backend.Read();
    const auto matches = c.cross_keyframe->Propose(
        images.left, map.frames.back(), map.frames, map.points, *c.factory);
    cross_stats = c.cross_keyframe->statistics();
    if (!matches.empty())
      created = c.backend.CommitCrossKeyframeLandmarks(token, matches);
  }
  LocalMultiviewStatistics multiview;
  if (c.config.model_multiview) {
    multiview = c.backend.RefineLocalLandmarks(c.backend.CurrentToken(),
                                               *c.model_multiview_cursor);
    *c.model_multiview_cursor = multiview.next_cursor;
  }
  if (c.cross_keyframe)
    c.cross_keyframe->Remember(images.left, c.backend.Read().frames.back());
  auto& out = *c.landmark_maintenance;
  out << keyframe << ',' << cross_stats.candidate_hosts << ','
      << cross_stats.neighborhood_scans << ',' << cross_stats.attempted << ','
      << cross_stats.matched << ',' << cross_stats.triangulated << ','
      << created << ',' << cross_stats.host_cursor << ','
      << cross_stats.budget_exhausted << ',' << link_stats.candidate_hosts
      << ',' << link_stats.neighborhood_scans << ',' << link_stats.point_scans
      << ',' << link_stats.attempted << ',' << link_stats.matched << ','
      << linked << ',' << link_stats.host_cursor << ','
      << link_stats.budget_exhausted << ',' << multiview.candidate_frames << ','
      << multiview.neighborhood_scans << ',' << multiview.observation_scans
      << ',' << multiview.candidates << ',' << multiview.refined << ','
      << multiview.next_cursor << ',' << multiview.budget_exhausted << '\n';
  if (!out) throw std::runtime_error("Cannot write landmark maintenance log");
}
}  // namespace

void LocalMappingWorker::RunCommittedFrame(const EurocPipelineUpdates& c,
                                           const StereoImages& images) {
  CheckOwner();
  // The formal map owner and the single local-BA schedule owner are this
  // worker.
  if (&c.backend != &backend())
    throw std::logic_error(
        "Local mapping cycle does not match worker map ownership");

  using Stage = FrontendStage;
  const int id = c.backend.CurrentToken().reference_frame;
  const bool keyframe = c.backend.Read().frames.back().keyframe;
  // M3 maintenance changes geometry_generation. Consume any finished local BA
  // result first, otherwise the next maintenance commit makes it stale and the
  // local optimization is silently discarded.
  if (keyframe && c.local_ba && c.local_ba->background() &&
      c.landmark_maintenance) {
    const auto applied = c.telemetry.Measure(
        Stage::kLocalBa, [&] { return c.local_ba->ApplyFeedback(c.backend); });
    if (applied.applied_previous) c.telemetry.AddBundle(applied.timing);
    c.telemetry.RecordLocalBundle(id, "before_maintenance", applied);
  }
  if (keyframe && c.landmark_maintenance)
    c.telemetry.Measure(Stage::kTriangulation,
                        [&] { UpdateLandmarks(c, images, id); });
  c.tracker.RememberTrackingCaches(images, c.backend.Read().frames.back(),
                                   c.telemetry);
  if (keyframe && c.config.multiview_triangulation)
    c.backend.ApplyLegacyUpdate(
        "multiview triangulation", [&](LocalMapWriteView map) {
          return c.telemetry.Measure(Stage::kTriangulation, [&] {
            return Retriangulate(
                c.reader.camera(), map.frames, map.points,
                std::max(0, id - c.config.ba_window * c.config.keyframe_gap));
          });
        });
  if (c.local_ba && !c.local_ba->scheduled() &&
      !config_.reclaim_retired_payloads)
    c.local_ba->ScheduleKeyframe(c.backend, c.tracker.optimizer(),
                                 c.joint_optimizer, c.config, c.hooks, keyframe,
                                 id, c.telemetry);
  if (async_session_ && keyframe)
    c.telemetry.Measure(Stage::kAliasSync, [&] {
      c.backend.SynchronizeLandmarkAliases(async_session_->fusion());
    });
  c.tracker.RememberRelocalizer(images, c.backend.Read().frames.back(),
                                c.telemetry);
  if (lifecycle_ && keyframe) {
    const auto aliases = c.backend.LocalLandmarkAliases();
    const auto canonicalize = [&](int point) {
      if (aliases) point = aliases->Canonical(point);
      if (async_session_)
        point = async_session_->fusion().Representative(point);
      return point;
    };
    const auto evidence = lifecycle_->Evaluate(c.backend, id, canonicalize);
    if (evidence && evidence->status == KeyframeLifecycleStatus::kEvaluated) {
      bool retired = false;
      if (config_.keyframe_lifecycle_apply_tracking) {
        c.backend.RetireTrackingKeyframe(evidence->candidate);
        retired = true;
      }
      if (config_.keyframe_lifecycle_apply_local_ba) {
        c.backend.RetireLocalBaKeyframe(evidence->candidate);
        retired = true;
      }
      if (retired) {
        lifecycle_->RecordRetired();
      }
    }
  }
  if (keyframe && !retired_observation_archive_.empty()) {
    const auto requirements = c.tracker.Requirements(config_.tracking_budget);
    const auto load = c.local_ba ? c.local_ba->Load() : std::nullopt;
    if (!load || load->submission_available) {
      size_t bytes = 0;
      const auto reclaimed = c.backend.ReclaimRetiredKeyframePayloads(
          retired_observation_archive_, requirements.host_frames, &bytes);
      if (lifecycle_) lifecycle_->RecordReclaimed(reclaimed, bytes);
    }
  }
  if (c.local_ba &&
      (c.local_ba->scheduled() || config_.reclaim_retired_payloads))
    c.local_ba->ScheduleKeyframe(c.backend, c.tracker.optimizer(),
                                 c.joint_optimizer, c.config, c.hooks, keyframe,
                                 id, c.telemetry);
  if (async_session_ && keyframe) {
    const auto map = c.backend.Read();
    const StereoFrame* previous =
        map.keyframes.size() > 1
            ? &map.frames[map.keyframes[map.keyframes.size() - 2]]
            : nullptr;
    last_enqueue_ms_ = c.telemetry.Measure(FrontendStage::kEnqueue, [&] {
      return async_session_->EnqueueKeyframe(map.frames.back(), previous,
                                             images, c.backend.CurrentToken());
    });
  }
}
}  // namespace keyframe
