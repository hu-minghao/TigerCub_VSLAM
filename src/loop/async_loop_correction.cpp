#include "extras/vslam_keyframe_localization/async_loop_correction.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

#include "extras/vslam_keyframe_localization/async_loop_graph.h"
#include "extras/vslam_keyframe_localization/local_mapping_backend.h"
#include "extras/vslam_keyframe_localization/loop_fusion_matches.h"
#include "extras/vslam_keyframe_localization/stereo_graph_correction.h"

namespace keyframe {
namespace {
using Clock = std::chrono::steady_clock;

double ElapsedMilliseconds(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start)
      .count();
}

bool ValidPose(const CameraPose& pose) {
  return pose.translation.allFinite() && pose.rotation.allFinite() &&
         (pose.rotation.transpose() * pose.rotation - Matrix3::Identity())
                 .norm() <= 1e-6 &&
         std::abs(pose.rotation.determinant() - 1.0) <= 1e-6;
}

bool SameGaugePose(const CameraPose& first, const CameraPose& second) {
  constexpr double kGaugeTolerance = 1e-7;
  const double angle = std::abs(
      Eigen::AngleAxisd(first.rotation.transpose() * second.rotation).angle());
  return (first.translation - second.translation).norm() <= kGaugeTolerance &&
         angle <= kGaugeTolerance;
}

bool ValidProposal(const AsyncLoopProposal& proposal, uint64_t epoch,
                   const std::vector<int>& live_keyframes,
                   const std::vector<StereoFrame>& frames) {
  if (proposal.sequence == 0 || proposal.base_epoch != epoch ||
      epoch == std::numeric_limits<uint64_t>::max() || !proposal.solve.usable ||
      !proposal.geometry.accepted ||
      !std::isfinite(proposal.solve.initial_cost) ||
      !std::isfinite(proposal.solve.final_cost) ||
      proposal.solve.iterations < 0 ||
      !ValidPose(proposal.geometry.current_from_reference) ||
      proposal.keyframe_ids.empty() ||
      proposal.keyframe_ids.size() > live_keyframes.size() ||
      proposal.before_poses.size() != proposal.keyframe_ids.size() ||
      proposal.after_poses.size() != proposal.keyframe_ids.size())
    return false;
  for (size_t i = 0; i < proposal.keyframe_ids.size(); ++i) {
    if (proposal.keyframe_ids[i] != live_keyframes[i] ||
        !ValidPose(proposal.before_poses[i]) ||
        !ValidPose(proposal.after_poses[i]))
      return false;
  }
  if (proposal.keyframe_ids.front() != live_keyframes.front() ||
      !SameGaugePose(proposal.before_poses.front(),
                     proposal.after_poses.front()) ||
      !SameGaugePose(frames[live_keyframes.front()].pose,
                     proposal.before_poses.front()))
    return false;
  auto contains_prefix_id = [&](int id) {
    return id >= 0 &&
           std::find(proposal.keyframe_ids.begin(), proposal.keyframe_ids.end(),
                     id) != proposal.keyframe_ids.end();
  };
  return contains_prefix_id(proposal.geometry.reference) &&
         contains_prefix_id(proposal.geometry.current);
}

const char* InvalidLoopSource(const AsyncLoopProposal& proposal,
                              const LocalMapToken& live,
                              const std::vector<StereoFrame>& frames) {
  const auto& source = proposal.constraint;
  if (!source.session || source.session != live.session ||
      source.camera_version != live.calibration_version)
    return "foreign_loop_context";
  if (!source.map_revision || source.map_revision > live.revision ||
      source.geometry_generation > live.geometry_generation)
    return "invalid_loop_source_version";
  const auto matches_frame = [&](int id, int64_t timestamp) {
    return id >= 0 && static_cast<size_t>(id) < frames.size() &&
           frames[id].keyframe && frames[id].id == id &&
           frames[id].timestamp == timestamp;
  };
  if (!source.accepted || source.reference != proposal.geometry.reference ||
      source.current != proposal.geometry.current ||
      !matches_frame(source.reference, source.reference_timestamp) ||
      !matches_frame(source.current, source.current_timestamp))
    return "invalid_loop_endpoints";
  return nullptr;
}

LoopEvent MakeEvent(const AsyncLoopProposal& proposal, const CameraPose& before,
                    const CameraPose& after) {
  LoopEvent event;
  event.reference = proposal.geometry.reference;
  event.current = proposal.geometry.current;
  event.score = proposal.score;
  event.stage = "committed";
  event.reason = "accepted";
  event.matches = proposal.geometry.matches;
  event.inliers = proposal.geometry.inliers;
  event.constraint = proposal.constraint;
  event.accepted = true;
  event.match_pixels = proposal.geometry.match_pixels;
  event.correction_m = (after.Center() - before.Center()).norm();
  event.correction_rad = std::abs(
      Eigen::AngleAxisd(before.rotation.transpose() * after.rotation).angle());
  event.initial_cost = proposal.solve.initial_cost;
  event.final_cost = proposal.solve.final_cost;
  event.iterations = proposal.solve.iterations;
  event.iteration_limit = 50;
  return event;
}

MapFusionResult PrepareFusion(
    const LoopGeometryResult& geometry, std::vector<StereoFrame>& frames,
    std::vector<Landmark>& points, StereoMapFusion& fusion, bool fast_path,
    bool targeted_observers, const StereoFactorFactory* reprojection = nullptr,
    const std::vector<std::vector<int>>& archived_points = {}) {
  if (fast_path)
    fusion.CanonicalizeAll(frames, points.size());
  else
    for (auto& frame : frames) fusion.Canonicalize(frame);
  const auto matches =
      PrepareLoopFusionMatches(geometry, frames, points, fusion, reprojection);
  const auto result =
      fusion.Apply(frames, points, geometry.current, matches, fast_path,
                   targeted_observers, archived_points);
  if (!fast_path)
    for (auto& frame : frames) fusion.Canonicalize(frame);
  fusion.Synchronize(points);
  return result;
}

template <typename BeforePublish, typename CommitMap>
bool ApplyCorrection(const AsyncLoopProposal& proposal, uint64_t& epoch,
                     const std::vector<StereoFrame>& frames,
                     const std::vector<Landmark>& points,
                     const std::vector<int>& keyframes, StereoMapFusion& fusion,
                     Relocalizer& relocalizer, LoopEvent& event,
                     AsyncLoopApplyTiming* timing,
                     std::shared_ptr<const StereoMapFusion>* committed_fusion,
                     BeforePublish before_publish, bool fast_path,
                     bool targeted_observers, bool pose_graph_only,
                     const std::vector<int>& archived_landmark_hosts,
                     CommitMap commit_map) {
  const Clock::time_point started = Clock::now();
  const Clock::time_point prepare_started = started;
  if (timing) *timing = {};
  auto finish = [&](bool applied) {
    if (timing) timing->total_ms = ElapsedMilliseconds(started);
    return applied;
  };

  if (frames.empty() || keyframes.empty()) return finish(false);
  std::vector<int> live_keyframes;
  live_keyframes.reserve(keyframes.size());
  int previous = -1;
  for (size_t i = 0; i < frames.size(); ++i) {
    if (frames[i].id != static_cast<int>(i)) return finish(false);
    if (!frames[i].keyframe) continue;
    if (static_cast<int>(i) <= previous) return finish(false);
    live_keyframes.push_back(static_cast<int>(i));
    previous = static_cast<int>(i);
  }
  if (live_keyframes != keyframes ||
      !ValidProposal(proposal, epoch, live_keyframes, frames))
    return finish(false);

  bool applied = false;
  try {
    applied = [&]() {
      StereoMapFusion candidate_fusion = fusion;

      std::vector<CameraPose> corrected_live_poses;
      corrected_live_poses.reserve(live_keyframes.size());
      std::unordered_map<int, size_t> proposal_index;
      proposal_index.reserve(proposal.keyframe_ids.size());
      for (size_t i = 0; i < proposal.keyframe_ids.size(); ++i)
        proposal_index.emplace(proposal.keyframe_ids[i], i);
      const CameraPose tail_delta = Compose(
          Inverse(proposal.before_poses.back()), proposal.after_poses.back());
      for (const int id : live_keyframes) {
        CameraPose corrected;
        const auto found = proposal_index.find(id);
        if (found != proposal_index.end()) {
          const size_t index = found->second;
          if (index == 0) {
            corrected = frames[id].pose;
          } else {
            corrected = Compose(frames[id].pose,
                                Compose(Inverse(proposal.before_poses[index]),
                                        proposal.after_poses[index]));
          }
        } else {
          corrected = Compose(frames[id].pose, tail_delta);
        }
        if (!ValidPose(corrected)) return false;
        corrected_live_poses.push_back(std::move(corrected));
      }

      if (proposal.based_on_live_poses &&
          !AcceptAsyncLoopResidual(proposal.geometry,
                                   corrected_live_poses.at(proposal_index.at(
                                       proposal.geometry.reference)),
                                   corrected_live_poses.at(proposal_index.at(
                                       proposal.geometry.current)))) {
        event.stage = "rejected";
        event.reason = "live_loop_residual_rejected";
        return false;
      }
      auto geometry =
          PrepareStereoGraphGeometry(live_keyframes, corrected_live_poses,
                                     frames, points, archived_landmark_hosts);
      std::vector<StereoFrame> candidate_frames;
      std::vector<Landmark> candidate_points;
      if (!pose_graph_only) {
        candidate_frames = frames;
        candidate_points.resize(points.size());
        InstallStereoGraphGeometry(geometry, candidate_frames,
                                   candidate_points);
        PrepareFusion(proposal.geometry, candidate_frames, candidate_points,
                      candidate_fusion, fast_path, targeted_observers);
      } else {
        if (candidate_fusion.HasAliases())
          candidate_fusion.Synchronize(geometry.points);
        candidate_frames.resize(frames.size());
        for (size_t i = 0; i < frames.size(); ++i) {
          candidate_frames[i].id = frames[i].id;
          candidate_frames[i].pose = geometry.poses[i];
        }
      }
      std::vector<CameraPose> candidate_cache_poses =
          relocalizer.PreparePoses(candidate_frames);
      LoopEvent candidate_event =
          MakeEvent(proposal, frames[proposal.geometry.current].pose,
                    candidate_frames[proposal.geometry.current].pose);
      std::shared_ptr<const StereoMapFusion> candidate_fusion_snapshot;
      if (committed_fusion)
        candidate_fusion_snapshot =
            std::make_shared<const StereoMapFusion>(candidate_fusion);
      try {
        before_publish(frames, candidate_frames, geometry.poses);
      } catch (const std::invalid_argument& error) {
        throw std::runtime_error(
            std::string("Async loop pre-publish callback failed: ") +
            error.what());
      }
      if (timing) timing->prepare_ms = ElapsedMilliseconds(prepare_started);

      const Clock::time_point publish_started = Clock::now();
      if (!commit_map(candidate_frames, candidate_points, geometry))
        return false;
      fusion.Swap(candidate_fusion);
      relocalizer.CommitPoses(candidate_cache_poses);
      using std::swap;
      swap(event, candidate_event);
      ++epoch;
      if (committed_fusion)
        *committed_fusion = std::move(candidate_fusion_snapshot);
      if (timing) timing->publish_ms = ElapsedMilliseconds(publish_started);
      return true;
    }();
  } catch (const std::invalid_argument&) {
    if (timing) timing->prepare_ms = ElapsedMilliseconds(prepare_started);
    return finish(false);
  }
  if (!applied && timing)
    timing->prepare_ms = ElapsedMilliseconds(prepare_started);
  return finish(applied);
}
}  // namespace

bool ApplyAsyncLoopCorrection(
    const AsyncLoopProposal& proposal, uint64_t& epoch,
    std::vector<StereoFrame>& frames, std::vector<Landmark>& points,
    const std::vector<int>& keyframes, StereoMapFusion& fusion,
    Relocalizer& relocalizer, LoopEvent& event, AsyncLoopApplyTiming* timing,
    std::shared_ptr<const StereoMapFusion>* committed_fusion,
    const AsyncLoopBeforePublish& before_publish, bool fast_path,
    bool targeted_observers) {
  return ApplyCorrection(
      proposal, epoch, frames, points, keyframes, fusion, relocalizer, event,
      timing, committed_fusion,
      [&](const auto& before, const auto& after, const auto&) {
        if (before_publish) before_publish(before, after);
      },
      fast_path, targeted_observers, false, {},
      [&](auto& candidate_frames, auto& candidate_points, const auto&) {
        frames.swap(candidate_frames);
        points.swap(candidate_points);
        return true;
      });
}

bool ApplyAsyncLoopCorrection(
    const AsyncLoopProposal& proposal, uint64_t& epoch,
    LocalMappingBackend& owner, StereoMapFusion& fusion,
    Relocalizer& relocalizer, LoopEvent& event, AsyncLoopApplyTiming* timing,
    std::shared_ptr<const StereoMapFusion>* committed_fusion,
    const AsyncLoopBeforeGeometryPublish& before_publish) {
  const auto token = owner.CurrentToken();
  const auto map = owner.Read();
  if (const char* reason = InvalidLoopSource(proposal, token, map.frames)) {
    event.stage = "rejected";
    event.reason = reason;
    if (timing) *timing = {};
    return false;
  }
  try {
    owner.LoadLoopArchiveEvidence(proposal.geometry.reference);
    owner.LoadLoopArchiveEvidence(proposal.geometry.current);
  } catch (const std::runtime_error&) {
    event.stage = "rejected";
    event.reason = "loop_archive_unavailable";
    if (timing) *timing = {};
    return false;
  }
  const auto& archived_hosts = owner.ArchivedLandmarkHosts();
  std::vector<int> canonical_hosts;
  if (!archived_hosts.empty() && fusion.HasAliases()) {
    canonical_hosts.resize(map.points.size(), -1);
    for (size_t point = 0; point < archived_hosts.size(); ++point) {
      const int host = archived_hosts[point];
      if (host < 0) continue;
      auto& representative_host =
          canonical_hosts.at(fusion.Representative(static_cast<int>(point)));
      if (representative_host < 0 || host < representative_host)
        representative_host = host;
    }
  }
  return ApplyCorrection(
      proposal, epoch, map.frames, map.points, map.keyframes, fusion,
      relocalizer, event, timing, committed_fusion,
      [&](const auto& before, const auto&, const auto& poses) {
        if (before_publish) before_publish(before, poses);
      },
      false, false, true,
      canonical_hosts.empty() ? archived_hosts : canonical_hosts,
      [&](auto&, auto&, const auto& geometry) {
        return owner.CommitGlobalGeometry(token, geometry);
      });
}

LoopFusionStatus ApplyAsyncLoopFusion(
    const LoopGeometryResult& geometry, LocalMappingBackend& owner,
    StereoMapFusion& fusion,
    std::shared_ptr<const StereoMapFusion>& committed_fusion, bool fast_path,
    bool targeted_observers) {
  const auto token = owner.CurrentToken();
  const auto map = owner.Read();
  auto frames = map.frames;
  auto points = map.points;
  auto candidate = fusion;
  std::optional<std::vector<Observation>> reference_archive, current_archive;
  try {
    reference_archive = owner.LoadLoopArchiveEvidence(geometry.reference);
    current_archive = owner.LoadLoopArchiveEvidence(geometry.current);
  } catch (const std::runtime_error&) {
    return LoopFusionStatus::kFailed;
  }
  const bool archived = reference_archive || current_archive;
  const auto* reprojection =
      (archived || owner.UsesRawImages()) ? &owner.FactorFactory() : nullptr;
  try {
    if (reference_archive)
      frames.at(geometry.reference).observations =
          std::move(*reference_archive);
    if (current_archive)
      frames.at(geometry.current).observations = std::move(*current_archive);
    const auto result = PrepareFusion(
        geometry, frames, points, candidate, fast_path, targeted_observers,
        reprojection, owner.ArchivedObservationPoints());
    if (result.merged == 0 && result.added == 0)
      return LoopFusionStatus::kUnchanged;
    // The decoded endpoint payload is evidence only. The archive keeps its
    // original IDs, which future readers resolve through the fusion aliases.
    if (reference_archive)
      std::vector<Observation>().swap(frames[geometry.reference].observations);
    if (current_archive)
      std::vector<Observation>().swap(frames[geometry.current].observations);
    auto snapshot = std::make_shared<const StereoMapFusion>(candidate);
    if (!owner.CommitGlobalCorrection(token, frames, points))
      return LoopFusionStatus::kFailed;
    fusion.Swap(candidate);
    committed_fusion = std::move(snapshot);
    return LoopFusionStatus::kCommitted;
  } catch (const std::invalid_argument&) {
    return LoopFusionStatus::kFailed;
  }
}

}  // namespace keyframe
