#include "extras/vslam_keyframe_localization/final_loop_optimization.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <set>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/async_loop_graph.h"
#include "extras/vslam_keyframe_localization/bundle_solver_internal.h"
#include "extras/vslam_keyframe_localization/final_loop_solver_internal.h"
#include "extras/vslam_keyframe_localization/loop_fusion_matches.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
#include "extras/vslam_keyframe_localization/stereo_graph_correction.h"

namespace keyframe {
namespace {
using Clock = std::chrono::steady_clock;
constexpr int kGraphIterations = 40;
constexpr int kJointIterations = 15;
constexpr size_t kMaximumLandmarks = 6000;
constexpr size_t kMaximumObservers = 24;
constexpr double kMinimumParallaxSine = .009;

class FinalLoopCheckpoint final : public ceres::IterationCallback {
 public:
  explicit FinalLoopCheckpoint(const std::function<void()>& checkpoint)
      : checkpoint_(checkpoint) {}
  ceres::CallbackReturnType operator()(
      const ceres::IterationSummary&) override {
    try {
      checkpoint_();
      return ceres::SOLVER_CONTINUE;
    } catch (...) {
      exception_ = std::current_exception();
      return ceres::SOLVER_ABORT;
    }
  }
  void Rethrow() const {
    if (exception_) std::rethrow_exception(exception_);
  }

 private:
  const std::function<void()>& checkpoint_;
  std::exception_ptr exception_;
};

struct PixelObservation {
  int node;
  const Observation* observation;
};
struct PointFactors {
  int id;
  bool cross_loop;
  size_t support;
  std::vector<PixelObservation> observations;
};

bool EdgeConsistent(const StereoPoseGraphEdge& edge,
                    const std::vector<CameraPose>& poses) {
  const Variables a(poses[edge.from]), b(poses[edge.to]);
  Eigen::Matrix<double, 6, 1> residual;
  FinalLoopPoseResidual cost(edge);
  cost(a.data.data(), b.data.data(), residual.data());
  // Match the existing graph acceptance envelope on a single edge.
  return residual.allFinite() && residual.squaredNorm() <= 144;
}

bool EdgeConsistentForAll(const std::vector<StereoPoseGraphEdge>& edges,
                          const std::vector<CameraPose>& poses) {
  return std::all_of(edges.begin(), edges.end(), [&](const auto& edge) {
    return EdgeConsistent(edge, poses);
  });
}

bool LoopCorrectionsValid(const std::vector<const LoopGeometryResult*>& loops,
                          const std::vector<int>& nodes_by_frame,
                          const std::vector<CameraPose>& poses) {
  for (const auto* loop : loops) {
    const auto& reference = poses[nodes_by_frame[loop->reference]];
    const auto& current = poses[nodes_by_frame[loop->current]];
    if (!AcceptAsyncLoopResidual(*loop, reference, current)) return false;
    const auto relative = Compose(current, Inverse(reference));
    const auto& measured = loop->current_from_reference;
    if ((relative.translation - measured.translation).norm() > .35 ||
        Eigen::AngleAxisd(measured.rotation.transpose() * relative.rotation)
                .angle() > .12)
      return false;
  }
  return true;
}

std::vector<PointFactors> SelectPoints(
    const StereoFactorFactory& factory, const StereoMapFusion& fusion,
    const std::vector<StereoFrame>& frames, const std::vector<Landmark>& points,
    const std::vector<int>& keyframes, const std::vector<bool>& affected,
    const std::set<int>& cross_points,
    const std::function<void()>& checkpoint) {
  std::vector<std::vector<PixelObservation>> tracks(points.size());
  for (size_t k = 0; k < keyframes.size(); ++k) {
    if (checkpoint) checkpoint();
    const auto& frame = frames[keyframes[k]];
    for (const auto& observation : frame.observations) {
      if (!factory.Valid(frame.pose, observation, points.at(observation.point)))
        continue;
      tracks[observation.point].push_back({static_cast<int>(k), &observation});
    }
  }

  std::vector<PointFactors> selected;
  for (size_t id = 0; id < tracks.size(); ++id) {
    auto& track = tracks[id];
    if (track.size() < 2 || fusion.Representative(id) != static_cast<int>(id))
      continue;
    const bool cross_loop = cross_points.count(static_cast<int>(id)) != 0;
    if (!cross_loop &&
        std::none_of(track.begin(), track.end(),
                     [&](const auto& o) { return affected[o.node]; }))
      continue;
    const bool stereo =
        std::any_of(track.begin(), track.end(),
                    [](const auto& o) { return o.observation->right >= 0; });
    const auto ray = [&](int node) {
      return (points[id].position - frames[keyframes[node]].pose.Center())
          .normalized()
          .eval();
    };
    const Vector3 first_ray = ray(track.front().node);
    const double parallax = first_ray.cross(ray(track.back().node)).norm();
    if ((!stereo && parallax < kMinimumParallaxSine) ||
        !std::isfinite(parallax))
      continue;
    const size_t support = track.size();
    if (support > kMaximumObservers && !cross_loop) {
      std::vector<PixelObservation> sampled;
      sampled.reserve(kMaximumObservers);
      for (size_t i = 0; i < kMaximumObservers; ++i)
        sampled.push_back(track[i * (support - 1) / (kMaximumObservers - 1)]);
      track.swap(sampled);
    }
    selected.push_back(
        {static_cast<int>(id), cross_loop, support, std::move(track)});
  }
  std::sort(selected.begin(), selected.end(),
            [](const auto& lhs, const auto& rhs) {
              if (lhs.cross_loop != rhs.cross_loop) return lhs.cross_loop;
              if (lhs.support != rhs.support) return lhs.support > rhs.support;
              return lhs.id < rhs.id;
            });
  if (selected.size() > kMaximumLandmarks) selected.resize(kMaximumLandmarks);
  return selected;
}

struct PixelErrors {
  double squared = 0;
  size_t observations = 0;
  bool valid = true;

  double Rmse() const {
    return observations && valid ? std::sqrt(squared / observations)
                                 : std::numeric_limits<double>::infinity();
  }
  void Add(const ceres::CostFunction& cost, const Variables& pose,
           const Vector3& point) {
    double residual[4]{};
    const double* parameters[] = {pose.data.data(), point.data()};
    if (!cost.Evaluate(parameters, residual, nullptr)) {
      valid = false;
      return;
    }
    // Evaluate on the same measurements before and after without changing
    // membership when a residual grows or a projection fails.
    for (int i = 0; i < cost.num_residuals(); ++i)
      squared += residual[i] * residual[i];
    valid &= std::isfinite(squared);
    ++observations;
  }
};

struct PixelFactor {
  const ceres::CostFunction* cost;
  int node;
  int point;
};

PixelErrors EvaluatePixels(const std::vector<PixelFactor>& factors,
                           const std::vector<Variables>& poses,
                           const std::vector<Landmark>& points) {
  PixelErrors errors;
  for (const auto& factor : factors)
    errors.Add(*factor.cost, poses[factor.node], points[factor.point].position);
  return errors;
}

}  // namespace

FinalLoopOptimizationResult OptimizeFinalLoops(
    LocalMapReadView map, const StereoFactorFactory& factory,
    const StereoMapFusion& online_fusion,
    const std::vector<StereoPoseGraphEdge>& online_edges,
    const std::vector<LoopGeometryResult>& new_loops,
    const std::function<void()>& checkpoint, double time_budget_ms,
    const std::vector<int>& archived_hosts,
    const std::vector<std::vector<int>>& archived_points,
    const std::vector<StereoFrame>& archived_endpoints) {
  FinalLoopOptimizationResult result;
  const auto reject = [&](const char* reason) {
    result.reason = reason;
    result.frames.clear();
    result.points.clear();
    result.fusion = StereoMapFusion{};
    return std::move(result);
  };
  if (new_loops.empty()) return reject("no_new_loops");
  if (map.keyframes.size() < 2 || !std::isfinite(time_budget_ms) ||
      time_budget_ms < 0)
    return reject("invalid_final_loop_problem");
  const auto started = Clock::now();
  const auto remaining_ms = [&] {
    return time_budget_ms -
           std::chrono::duration<double, std::milli>(Clock::now() - started)
               .count();
  };
  const auto timed_out = [&] {
    return time_budget_ms > 0 && remaining_ms() <= 0;
  };
  if (timed_out()) return reject("final_loop_budget_exhausted");

  std::vector<CameraPose> initial;
  std::vector<int> nodes_by_frame(map.frames.size(), -1);
  for (int id : map.keyframes) {
    if (id < 0 || static_cast<size_t>(id) >= map.frames.size() ||
        nodes_by_frame[id] >= 0 || map.frames[id].id != id ||
        !map.frames[id].keyframe)
      return reject("invalid_final_loop_keyframes");
    nodes_by_frame[id] = static_cast<int>(initial.size());
    initial.push_back(map.frames[id].pose);
  }

  std::vector<StereoPoseGraphEdge> base_edges;
  std::set<std::pair<int, int>> pairs;
  for (size_t i = 1; i < initial.size(); ++i) {
    StereoPoseGraphEdge edge;
    edge.from = static_cast<int>(i) - 1;
    edge.to = static_cast<int>(i);
    edge.measurement = Compose(initial[i - 1], Inverse(initial[i]));
    edge.translation_sigma_m = .04;
    edge.rotation_sigma_rad = .015;
    base_edges.push_back(edge);
  }
  for (const auto& edge : online_edges) {
    if (!edge.loop) continue;
    if (edge.from < 0 || edge.to < 0 || edge.from == edge.to ||
        static_cast<size_t>(edge.from) >= initial.size() ||
        static_cast<size_t>(edge.to) >= initial.size())
      return reject("invalid_online_loop_edge");
    if (pairs.insert(std::minmax(edge.from, edge.to)).second)
      base_edges.push_back(edge);
  }

  auto graph_edges = base_edges;
  std::vector<const LoopGeometryResult*> accepted;
  std::vector<bool> affected(initial.size(), false);
  for (const auto& loop : new_loops) {
    if (!loop.accepted || loop.reference < 0 || loop.current < 0 ||
        static_cast<size_t>(loop.reference) >= nodes_by_frame.size() ||
        static_cast<size_t>(loop.current) >= nodes_by_frame.size())
      return reject("invalid_final_loop_edge");
    const int from = nodes_by_frame[loop.reference],
              to = nodes_by_frame[loop.current];
    if (from < 0 || to < 0 || from == to)
      return reject("invalid_final_loop_endpoint");
    const auto endpoints = std::minmax(from, to);
    if (!pairs.insert(endpoints).second) continue;
    StereoPoseGraphEdge edge;
    edge.from = from;
    edge.to = to;
    edge.measurement = Inverse(loop.current_from_reference);
    edge.information_diagonal = loop.constraint.information_diagonal;
    edge.loop = true;
    graph_edges.push_back(edge);
    accepted.push_back(&loop);
    std::fill(affected.begin() + endpoints.first,
              affected.begin() + endpoints.second + 1, true);
  }
  if (accepted.empty()) return reject("no_novel_loop_edges");
  if (timed_out()) return reject("final_loop_budget_exhausted");

  StereoPoseGraphResult graph;
  try {
    graph = OptimizeStereoPoseGraph(initial, graph_edges, kGraphIterations,
                                    checkpoint, {},
                                    time_budget_ms > 0 ? remaining_ms() : 0);
  } catch (const std::invalid_argument&) {
    return reject("invalid_final_pose_graph");
  }
  if (!graph.usable || !EdgeConsistentForAll(graph_edges, graph.poses) ||
      !LoopCorrectionsValid(accepted, nodes_by_frame, graph.poses) ||
      !FinalCorrectionMagnitudeValid(initial, graph.poses))
    return reject(graph.budget_exhausted ? "final_loop_budget_exhausted"
                                         : "final_pose_graph_rejected");
  result.graph_only_poses = graph.poses;
  result.frames = map.frames;
  result.points = map.points;
  result.fusion = online_fusion;
  try {
    const auto geometry = PrepareStereoGraphGeometry(
        map.keyframes, graph.poses, map.frames, map.points, archived_hosts);
    InstallStereoGraphGeometry(geometry, result.frames, result.points);
  } catch (const std::invalid_argument&) {
    return reject("invalid_final_graph_geometry");
  }
  result.fusion.Synchronize(result.points);
  if (!RestoreFinalLoopArchive(archived_endpoints, result.fusion,
                               result.frames))
    return reject("invalid_final_loop_archive");

  std::set<int> cross_points;
  for (const auto* loop : accepted) {
    if (checkpoint) checkpoint();
    if (timed_out()) return reject("final_loop_budget_exhausted");
    try {
      auto matches = PrepareLoopFusionMatches(
          *loop, result.frames, result.points, result.fusion, nullptr);
      const auto& reference = result.frames[loop->reference];
      const auto& current = result.frames[loop->current];
      matches.erase(std::remove_if(matches.begin(), matches.end(),
                                   [&](const auto& match) {
                                     return !HasConsistentEndpointReprojection(
                                         factory, reference, current, match,
                                         result.points);
                                   }),
                    matches.end());
      const auto fusion =
          result.fusion.Apply(result.frames, result.points, loop->current,
                              matches, true, true, archived_points);
      result.merged_points += fusion.merged;
      for (const auto& pair : loop->pairs)
        if (pair.reference_point >= 0 && pair.current_point >= 0) {
          const int id = result.fusion.Representative(pair.reference_point);
          const auto has_observation = [&](int frame) {
            const auto& observations = result.frames[frame].observations;
            return std::any_of(observations.begin(), observations.end(),
                               [&](const auto& o) { return o.point == id; });
          };
          if (id == result.fusion.Representative(pair.current_point) &&
              has_observation(loop->reference) &&
              has_observation(loop->current))
            cross_points.insert(id);
        }
    } catch (const std::invalid_argument&) {
      return reject("invalid_final_loop_associations");
    }
  }
  std::set<int> canonical_cross;
  for (int id : cross_points)
    canonical_cross.insert(result.fusion.Representative(id));
  const auto selected =
      SelectPoints(factory, result.fusion, result.frames, result.points,
                   map.keyframes, affected, canonical_cross, checkpoint);
  result.optimized_points = selected.size();
  result.cross_loop_points =
      std::count_if(selected.begin(), selected.end(),
                    [](const auto& point) { return point.cross_loop; });
  if (selected.empty() || !result.cross_loop_points)
    return reject("insufficient_final_loop_point_support");
  if (timed_out()) return reject("final_loop_budget_exhausted");

  std::vector<Variables> poses;
  poses.reserve(graph.poses.size());
  for (const auto& pose : graph.poses) poses.emplace_back(pose);
  const auto graph_variables = poses;
  const auto graph_points = result.points;
  std::vector<PixelFactor> train, validation;
  std::vector<std::unique_ptr<ceres::CostFunction>> validation_costs;
  auto ordering = std::make_shared<ceres::ParameterBlockOrdering>();
  ceres::Problem problem;
  for (auto& pose : poses) {
    problem.AddParameterBlock(pose.data.data(), 6);
    ordering->AddElementToGroup(pose.data.data(), 1);
  }
  problem.SetParameterBlockConstant(poses.front().data.data());
  AddFinalLoopPosePriors(problem, graph.poses, poses);
  for (const auto& point : selected) {
    if (checkpoint && point.id % 32 == 0) checkpoint();
    if (timed_out()) return reject("final_loop_budget_exhausted");
    auto* xyz = result.points[point.id].position.data();
    problem.AddParameterBlock(xyz, 3);
    ordering->AddElementToGroup(xyz, 0);
    for (size_t i = 0; i < point.observations.size(); ++i) {
      const auto& sample = point.observations[i];
      auto cost = factory.MakeCost(*sample.observation);
      const PixelFactor factor{cost.get(), sample.node, point.id};
      // Hold out one intermediate observation on a rotating subset of tracks,
      // keeping the first and last measurements in the solved cohort.
      if (point.id % 5 == 0 && point.observations.size() >= 4 &&
          i == point.observations.size() / 2) {
        validation.push_back(factor);
        validation_costs.push_back(std::move(cost));
        continue;
      }
      train.push_back(factor);
      problem.AddResidualBlock(cost.release(), new ceres::HuberLoss(1.0),
                               poses[sample.node].data.data(), xyz);
    }
  }
  result.pixel_observations = train.size();
  result.validation_observations = validation.size();
  // New-loop pixels and compressed new-loop edge share evidence. Keep the
  // compressed edge for initialization and validation, and use pixels here.
  for (const auto& edge : base_edges) {
    auto* cost =
        new ceres::AutoDiffCostFunction<FinalLoopPoseResidual, 6, 6, 6>(
            new FinalLoopPoseResidual(edge));
    problem.AddResidualBlock(
        cost, edge.loop ? new ceres::HuberLoss(3) : nullptr,
        poses[edge.from].data.data(), poses[edge.to].data.data());
  }
  const auto train_before =
      EvaluatePixels(train, graph_variables, graph_points);
  const auto holdout_before =
      EvaluatePixels(validation, graph_variables, graph_points);
  result.initial_pixel_rmse = train_before.Rmse();
  if (!train_before.valid || !holdout_before.valid)
    return reject("invalid_initial_pixel_projections");

  FinalLoopCheckpoint callback(checkpoint);
  ceres::Solver::Options options;
  options.max_num_iterations = kJointIterations;
  options.linear_solver_type = ceres::SPARSE_SCHUR;
  options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
  options.linear_solver_ordering = std::move(ordering);
  options.num_threads = 2;
  options.function_tolerance = 1e-6;
  if (checkpoint) options.callbacks.push_back(&callback);
  if (time_budget_ms > 0) {
    if (timed_out()) return reject("final_loop_budget_exhausted");
    options.max_solver_time_in_seconds = remaining_ms() / 1000;
  }
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  callback.Rethrow();
  if (!summary.IsSolutionUsable() || !std::isfinite(summary.final_cost) ||
      summary.final_cost >= summary.initial_cost)
    return reject("final_joint_solve_rejected");
  const auto train_after = EvaluatePixels(train, poses, result.points);
  const auto holdout_after = EvaluatePixels(validation, poses, result.points);
  result.final_pixel_rmse = train_after.Rmse();
  if (!train_after.valid ||
      result.final_pixel_rmse > result.initial_pixel_rmse ||
      !holdout_after.valid ||
      (!validation.empty() &&
       holdout_after.Rmse() > 1.10 * holdout_before.Rmse() + .1))
    return reject("final_joint_pixel_evidence_rejected");

  std::vector<CameraPose> corrected{initial.front()};
  for (size_t i = 1; i < poses.size(); ++i)
    corrected.push_back(poses[i].Pose());
  if (!FinalJointPoseUpdateValid(graph.poses, corrected))
    return reject("final_joint_pose_prior_rejected");
  if (!EdgeConsistentForAll(graph_edges, corrected) ||
      !LoopCorrectionsValid(accepted, nodes_by_frame, corrected) ||
      !FinalCorrectionMagnitudeValid(initial, corrected))
    return reject("final_joint_loop_residual_rejected");
  std::vector<Vector3> estimated_points;
  estimated_points.reserve(selected.size());
  for (const auto& point : selected) {
    const auto& estimate = result.points[point.id];
    for (const auto& sample : point.observations)
      if (!factory.Valid(corrected[sample.node], *sample.observation, estimate))
        return reject("invalid_final_point_projection");
    estimated_points.push_back(estimate.position);
  }
  try {
    const auto final_geometry = PrepareStereoGraphGeometry(
        map.keyframes, corrected, result.frames, graph_points, archived_hosts);
    InstallStereoGraphGeometry(final_geometry, result.frames, result.points);
  } catch (const std::invalid_argument&) {
    return reject("invalid_final_joint_geometry");
  }
  for (size_t i = 0; i < selected.size(); ++i) {
    auto& point = result.points[selected[i].id].position;
    if ((point - estimated_points[i]).norm() > 1e-6) ++result.updated_points;
    point = estimated_points[i];
  }
  if (!result.updated_points) return reject("no_final_point_refinement");
  result.fusion.Synchronize(result.points);
  for (const auto& endpoint : archived_endpoints)
    std::vector<Observation>().swap(result.frames[endpoint.id].observations);
  result.usable = true;
  result.reason = "accepted";
  return result;
}
}  // namespace keyframe
