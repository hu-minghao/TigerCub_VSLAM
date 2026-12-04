#include "extras/vslam_keyframe_localization/bundle_solver.h"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "extras/vslam_keyframe_localization/bundle_solver_internal.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"

namespace keyframe {

WindowBundleResult SolveWindowBundle(
    const StereoFactorFactory& factory, WindowBundleData& data, int iterations,
    const std::function<void()>& checkpoint,
    std::optional<std::chrono::steady_clock::time_point> deadline) {
  using Clock = std::chrono::steady_clock;
  WindowBundleResult result;
  result.keep_mask.resize(data.features.size());
  if (data.poses.size() < 2 || iterations <= 0) {
    result.usable = true;
    return result;
  }
  const auto build_started = Clock::now();
  const auto budget_expired = [&] {
    if (!deadline || Clock::now() < *deadline) return false;
    result.timing.build_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - build_started)
            .count();
    result.usable = true;
    return true;
  };
  if (budget_expired()) return result;
  std::vector<Variables> variables;
  variables.reserve(data.poses.size());
  for (const auto& pose : data.poses) variables.emplace_back(pose);
  ceres::Problem problem;
  for (size_t i = 0; i < data.features.size(); ++i) {
    if (budget_expired()) return result;
    bool used = false;
    for (const auto& [slot, feature] : data.features[i]) {
      problem.AddResidualBlock(
          factory.MakeCost(feature).release(), new ceres::HuberLoss(1.0),
          variables[i].data.data(), data.positions[slot].data());
      used = true;
    }
    if (used && (static_cast<int>(i) < data.fixed_count))
      problem.SetParameterBlockConstant(variables[i].data.data());
  }
  ceres::Solver::Options options;
  options.max_num_iterations = iterations;
  options.linear_solver_type = ceres::SPARSE_SCHUR;
  options.num_threads = 2;
  options.function_tolerance = 1e-6;
  BundleCheckpoint callback(checkpoint);
  if (checkpoint) options.callbacks.push_back(&callback);
  result.timing.build_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - build_started)
                               .count();
  const auto solve_started = Clock::now();
  if (deadline) {
    const auto remaining = *deadline - solve_started;
    if (remaining <= Clock::duration::zero()) {
      budget_expired();
      return result;
    }
    options.max_solver_time_in_seconds =
        std::min(options.max_solver_time_in_seconds,
                 std::chrono::duration<double>(remaining).count());
  }
  result.timing.solver_started = true;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  result.timing.solve_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - solve_started)
                               .count();
  if (!summary.IsSolutionUsable()) {
    result.error = "Stereo BA failed: " + summary.BriefReport();
    return result;
  }
  const auto postprocess_started = std::chrono::steady_clock::now();
  for (size_t i = 0; i < data.poses.size(); ++i)
    data.poses[i] = variables[i].Pose();
  for (size_t i = 0; i < data.features.size(); ++i)
    for (size_t j = 0; j < data.features[i].size(); ++j) {
      const auto& [slot, feature] = data.features[i][j];
      result.keep_mask[i][feature.point] =
          factory.Inlier(data.poses[i], feature, Landmark{data.positions[slot]},
                         3.5)
              ? 1
              : 0;
    }
  result.timing.postprocess_ms =
      std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - postprocess_started)
          .count();
  result.usable = true;
  return result;
}

WindowBundleResult SolveWindowBundle(const Camera& camera,
                                     WindowBundleData& data, int iterations,
                                     const std::function<void()>& checkpoint) {
  return SolveWindowBundle(StereoFactorFactory(camera), data, iterations,
                           checkpoint);
}
}  // namespace keyframe
