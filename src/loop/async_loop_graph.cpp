#include "extras/vslam_keyframe_localization/async_loop_graph.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace keyframe {
namespace {
bool ValidPose(const CameraPose& pose) {
  return pose.translation.allFinite() && pose.rotation.allFinite() &&
         (pose.rotation.transpose() * pose.rotation - Matrix3::Identity())
                 .norm() <= 1e-6 &&
         std::abs(pose.rotation.determinant() - 1.0) <= 1e-6;
}

size_t NodeForFrame(const std::vector<int>& keyframe_ids, int frame) {
  const auto found = std::find(keyframe_ids.begin(), keyframe_ids.end(), frame);
  if (found == keyframe_ids.end())
    throw std::invalid_argument("Async loop endpoint is not a graph keyframe");
  return static_cast<size_t>(found - keyframe_ids.begin());
}

bool WithinEdgeResidual(const CameraPose& predicted, const CameraPose& measured,
                        const std::array<double, 6>& information) {
  // Allow four times the graph's Huber transition on an individual edge.
  constexpr double kMaximumResidual = 12.0;
  const Vector3 translation = predicted.translation - measured.translation;
  const Eigen::AngleAxisd rotation(measured.rotation.transpose() *
                                   predicted.rotation);
  const Vector3 angle_axis = rotation.angle() * rotation.axis();
  double squared = 0;
  for (int axis = 0; axis < 3; ++axis) {
    squared += information[axis] * translation[axis] * translation[axis] +
               information[axis + 3] * angle_axis[axis] * angle_axis[axis];
  }
  return squared <= kMaximumResidual * kMaximumResidual;
}

bool AcceptOdometryResidual(const StereoPoseGraphEdge& edge,
                            const std::vector<CameraPose>& poses) {
  if (edge.loop) return true;
  const double translation_information =
      1.0 / (edge.translation_sigma_m * edge.translation_sigma_m);
  const double rotation_information =
      1.0 / (edge.rotation_sigma_rad * edge.rotation_sigma_rad);
  const auto information = edge.information_diagonal.value_or(
      std::array<double, 6>{translation_information, translation_information,
                            translation_information, rotation_information,
                            rotation_information, rotation_information});
  return WithinEdgeResidual(Compose(poses[edge.from], Inverse(poses[edge.to])),
                            edge.measurement, information);
}

}  // namespace

LoopEvidenceComparison CompareLoopEvidence(const CameraPose& candidate,
                                           const CameraPose& support,
                                           const CameraPose& reference,
                                           const CameraPose& current,
                                           const CameraPose& support_reference,
                                           const CameraPose& support_current) {
  // Bridge nearby endpoints in the same live chart. The only transform
  // spanning the revisited regions is the independently measured loop.
  const auto old_reference_from_reference =
      Compose(support_reference, Inverse(reference));
  const auto current_from_old_current =
      Compose(current, Inverse(support_current));
  const auto predicted = Compose(
      current_from_old_current, Compose(support, old_reference_from_reference));
  const double translation =
      (candidate.translation - predicted.translation).norm();
  const double rotation =
      Eigen::AngleAxisd(predicted.rotation.transpose() * candidate.rotation)
          .angle();
  const double span = old_reference_from_reference.translation.norm() +
                      current_from_old_current.translation.norm();
  return {translation, rotation,
          translation <= .25 + std::min(.35, .04 * span) && rotation <= .10};
}

const StereoPoseGraphEdge* FindNearbyCommittedLoop(
    const std::vector<StereoPoseGraphEdge>& edges, int reference_node,
    int current_node) {
  // Allow the current endpoint to span the detector's 10-keyframe cooldown.
  // Both endpoints must still be local to their candidate counterparts.
  constexpr int kEndpointRadius = 18;
  const StereoPoseGraphEdge* nearest = nullptr;
  int shortest = 2 * kEndpointRadius + 1;
  for (const auto& edge : edges) {
    if (!edge.loop) continue;
    const int left = std::abs(edge.from - reference_node);
    const int right = std::abs(edge.to - current_node);
    if (std::max(left, right) > kEndpointRadius || left + right == 0) continue;
    if (left + right >= shortest) continue;
    shortest = left + right;
    nearest = &edge;
  }
  return nearest;
}

bool AcceptAsyncLoopResidual(const LoopGeometryResult& geometry,
                             const CameraPose& reference,
                             const CameraPose& current) {
  return WithinEdgeResidual(Compose(reference, Inverse(current)),
                            Inverse(geometry.current_from_reference),
                            geometry.constraint.information_diagonal);
}

void AsyncLoopGraph::Remember(const AsyncLoopTask& task) {
  if (task.source_epoch > committed_epoch_)
    throw std::invalid_argument("Async task comes from a future graph epoch");
  if (!task.frame.keyframe || task.frame.id < 0 || !ValidPose(task.frame.pose))
    throw std::invalid_argument("Async graph requires a valid keyframe packet");
  if (!keyframe_ids_.empty() && task.frame.id <= keyframe_ids_.back())
    throw std::invalid_argument("Async graph keyframe IDs must increase");
  if (!keyframe_ids_.empty() &&
      (!task.has_previous || !ValidPose(task.previous_from_current)))
    throw std::invalid_argument("Async keyframe is missing valid odometry");

  auto candidate_ids = keyframe_ids_;
  auto candidate_poses = graph_poses_;
  auto candidate_edges = edges_;
  if (candidate_ids.empty()) {
    candidate_poses.push_back(task.frame.pose);
  } else {
    const size_t previous_node = candidate_ids.size() - 1;
    StereoPoseGraphEdge odometry;
    odometry.from = static_cast<int>(previous_node);
    odometry.to = static_cast<int>(previous_node + 1);
    odometry.measurement = task.previous_from_current;
    odometry.translation_sigma_m = .03;
    odometry.rotation_sigma_rad = .01;
    candidate_edges.push_back(odometry);
    candidate_poses.push_back(
        Compose(Inverse(task.previous_from_current), candidate_poses.back()));
  }
  if (!ValidPose(candidate_poses.back()))
    throw std::invalid_argument(
        "Async odometry produced an invalid graph pose");
  candidate_ids.push_back(task.frame.id);

  keyframe_ids_.swap(candidate_ids);
  graph_poses_.swap(candidate_poses);
  edges_.swap(candidate_edges);
}

PreparedAsyncLoopGraph AsyncLoopGraph::PrepareLoop(
    const LoopGeometryResult& geometry, double score,
    const std::function<void()>& checkpoint, const LocalMapToken& source,
    const std::vector<CameraPose>* live_poses, double time_budget_ms) const {
  PreparedAsyncLoopGraph prepared;
  if (!geometry.accepted ||
      committed_epoch_ == std::numeric_limits<uint64_t>::max())
    return prepared;
  const auto& information = geometry.constraint.information_diagonal;
  if (std::any_of(information.begin(), information.end(), [](double weight) {
        return !std::isfinite(weight) || weight <= 0;
      }))
    return prepared;
  const auto pair = std::make_pair(geometry.reference, geometry.current);
  if (loop_pairs_.count(pair)) return prepared;

  const size_t reference = NodeForFrame(keyframe_ids_, geometry.reference);
  const size_t current = NodeForFrame(keyframe_ids_, geometry.current);
  if (reference == current || !ValidPose(geometry.current_from_reference))
    throw std::invalid_argument("Async loop geometry has invalid endpoints");

  StereoPoseGraphEdge loop;
  loop.from = static_cast<int>(reference);
  loop.to = static_cast<int>(current);
  loop.measurement = Inverse(geometry.current_from_reference);
  loop.information_diagonal = information;
  loop.loop = true;
  std::vector<StereoPoseGraphEdge> candidate_edges = edges_;
  const auto& initial = live_poses ? *live_poses : graph_poses_;
  if (initial.size() != keyframe_ids_.size()) return prepared;
  if (live_poses) {
    for (auto& edge : candidate_edges) {
      if (!edge.loop)
        edge.measurement =
            Compose(initial[edge.from], Inverse(initial[edge.to]));
    }
  }
  candidate_edges.push_back(loop);
  const StereoPoseGraphResult solve = OptimizeStereoPoseGraph(
      initial, candidate_edges, 50, checkpoint, {}, time_budget_ms);
  prepared.proposal_.base_epoch = committed_epoch_;
  prepared.proposal_.keyframe_ids = keyframe_ids_;
  prepared.proposal_.before_poses = initial;
  prepared.proposal_.based_on_live_poses = live_poses != nullptr;
  prepared.proposal_.geometry = geometry;
  prepared.proposal_.constraint = geometry.constraint;
  prepared.proposal_.constraint.session = source.session;
  prepared.proposal_.constraint.map_revision = source.revision;
  prepared.proposal_.constraint.geometry_generation =
      source.geometry_generation;
  prepared.proposal_.constraint.camera_version = source.calibration_version;
  prepared.proposal_.solve = solve;
  prepared.proposal_.score = score;
  if (!solve.usable) return prepared;
  if (!AcceptAsyncLoopResidual(geometry, solve.poses[reference],
                               solve.poses[current])) {
    prepared.proposal_.constraint.reason = "graph_loop_residual_rejected";
    return prepared;
  }
  if (!std::all_of(candidate_edges.begin(), candidate_edges.end(),
                   [&](const StereoPoseGraphEdge& edge) {
                     return AcceptOdometryResidual(edge, solve.poses);
                   })) {
    prepared.proposal_.constraint.reason = "graph_odometry_residual_rejected";
    return prepared;
  }

  prepared.poses_ = solve.poses;
  prepared.edges_ = std::move(candidate_edges);
  prepared.loop_pairs_ = loop_pairs_;
  prepared.loop_pairs_.insert(pair);
  prepared.proposal_.after_poses = solve.poses;
  prepared.usable_ = true;
  return prepared;
}

bool AsyncLoopGraph::Commit(PreparedAsyncLoopGraph& prepared,
                            const AsyncLoopAck& acknowledgement) noexcept {
  if (!prepared.usable_ || !acknowledgement.accepted ||
      acknowledgement.sequence == 0 ||
      acknowledgement.base_epoch != committed_epoch_ ||
      prepared.proposal_.base_epoch != committed_epoch_ ||
      acknowledgement.event.reference !=
          prepared.proposal_.geometry.reference ||
      acknowledgement.event.current != prepared.proposal_.geometry.current ||
      committed_epoch_ == std::numeric_limits<uint64_t>::max())
    return false;
  graph_poses_.swap(prepared.poses_);
  edges_.swap(prepared.edges_);
  loop_pairs_.swap(prepared.loop_pairs_);
  ++committed_epoch_;
  prepared.usable_ = false;
  return true;
}

}  // namespace keyframe
