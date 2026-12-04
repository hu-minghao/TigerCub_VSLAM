#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "extras/vslam_keyframe_localization/bundle_solver.h"
#include "extras/vslam_keyframe_localization/bundle_solver_internal.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"

namespace keyframe {
namespace {
CameraPose PnPPose(const cv::Mat& vector, const cv::Mat& translation) {
  cv::Mat rotation;
  cv::Rodrigues(vector, rotation);
  CameraPose pose;
  for (int row = 0; row < 3; ++row) {
    pose.translation[row] = translation.at<double>(row);
    for (int col = 0; col < 3; ++col)
      pose.rotation(row, col) = rotation.at<double>(row, col);
  }
  return pose;
}

// OpenCV can report a consensus inconsistent with the pose returned after its
// final EPNP fit. Check the same left-image gate independently before Ceres.
bool HasPnPSupport(const Camera& camera, const CameraPose& pose,
                   const std::vector<Observation>& consensus,
                   const std::vector<Landmark>& points) {
  if (!pose.rotation.allFinite() || !pose.translation.allFinite()) return false;
  int support = 0;
  for (const auto& observation : consensus) {
    const Vector3 local = pose.Transform(points.at(observation.point).position);
    if (!local.allFinite() || local.z() <= 0) continue;
    const double u = camera.fx * local.x() / local.z() + camera.cx;
    const double v = camera.fy * local.y() / local.z() + camera.cy;
    if (std::isfinite(u) && std::isfinite(v) &&
        std::hypot(u - observation.pixel.x, v - observation.pixel.y) <= 1.5 &&
        ++support >= 15)
      return true;
  }
  return false;
}

bool IsRigidPose(const CameraPose& pose) {
  if (!pose.rotation.allFinite() || !pose.translation.allFinite()) return false;
  const Matrix3 gram = pose.rotation.transpose() * pose.rotation;
  return (gram - Matrix3::Identity()).cwiseAbs().maxCoeff() <= 1e-6 &&
         std::abs(pose.rotation.determinant() - 1) <= 1e-6;
}

bool HasPriorSupport(const StereoFactorFactory& factory, const CameraPose& pose,
                     const std::vector<Observation>& consensus,
                     const std::vector<Landmark>& points) {
  if (!IsRigidPose(pose)) return false;
  int support = 0;
  for (const auto& observation : consensus)
    if (factory.Inlier(pose, observation, points.at(observation.point), 2.5) &&
        ++support >= 15)
      return true;
  return false;
}
}  // namespace

StereoOptimizer::StereoOptimizer(
    Camera camera, std::shared_ptr<const StereoFactorFactory> factory,
    TrackingBudget budget)
    : camera_(camera),
      factory_(factory ? std::move(factory)
                       : std::make_shared<StereoFactorFactory>(camera)),
      budget_(budget) {}

namespace {
bool OptimizePoseImpl(const StereoFactorFactory& factory, CameraPose& pose,
                      const std::vector<Observation>& observations,
                      const std::vector<Landmark>& points, int iterations) {
  Variables variables(pose);
  ceres::Problem problem;
  for (const auto& observation : observations) {
    // Ceres holds these blocks constant; it never modifies the shared map.
    double* point =
        const_cast<double*>(points.at(observation.point).position.data());
    problem.AddResidualBlock(factory.MakeCost(observation).release(),
                             new ceres::HuberLoss(1.0), variables.data.data(),
                             point);
    problem.SetParameterBlockConstant(point);
  }
  ceres::Solver::Options options;
  options.max_num_iterations = iterations;
  options.linear_solver_type = ceres::DENSE_QR;
  options.num_threads = 1;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable()) return false;
  pose = variables.Pose();
  return true;
}
}  // namespace

bool StereoOptimizer::TryRefineTrackedPose(StereoFrame& frame,
                                           const std::vector<Landmark>& points,
                                           PoseDiagnostics* diagnostics) const {
  constexpr double kMaxCenterCorrection = .05;
  constexpr double kMaxAngleRadians = .017453292519943295;
  const auto& prior = frame.pose;
  if (!IsRigidPose(prior)) return false;

  // Anchor alignment adjusts measurements on a cohort that has just passed
  // robust tracking. A substantial loss of support requires a fresh RANSAC.
  const size_t inputs = frame.observations.size();
  const size_t minimum_support = std::max<size_t>(15, inputs - inputs / 10);
  std::vector<Observation> prior_inliers;
  prior_inliers.reserve(inputs);
  const auto inlier = [&](const CameraPose& pose, const Observation& obs) {
    return factory_->InlierForValidatedMeasurement(pose, obs, points[obs.point],
                                                   2.5);
  };
  for (const auto& observation : frame.observations) {
    if (!factory_->ValidMeasurement(observation)) return false;
    if (inlier(prior, observation)) prior_inliers.push_back(observation);
  }
  if (prior_inliers.size() < minimum_support) return false;

  auto refined = prior;
  if (!OptimizePoseImpl(*factory_, refined, prior_inliers, points,
                        std::min(3, budget_.pose_refine_iterations)) ||
      !IsRigidPose(refined) ||
      (refined.Center() - prior.Center()).norm() > kMaxCenterCorrection ||
      Eigen::AngleAxisd(refined.rotation * prior.rotation.transpose()).angle() >
          kMaxAngleRadians) {
    return false;
  }

  std::vector<Observation> accepted;
  accepted.reserve(inputs);
  for (const auto& observation : frame.observations)
    if (inlier(refined, observation)) accepted.push_back(observation);
  if (accepted.size() < prior_inliers.size()) return false;
  frame.pose = refined;
  frame.observations = std::move(accepted);
  if (diagnostics)
    *diagnostics = {static_cast<int>(inputs), 0,
                    static_cast<int>(frame.observations.size())};
  return true;
}

bool StereoOptimizer::Track(StereoFrame& frame,
                            const std::vector<Landmark>& points,
                            PoseDiagnostics* diagnostics) const {
  if (factory_->kind() == StereoFactorKind::kModelPixel)
    return TrackModelPixels(*factory_, frame, points, camera_, diagnostics,
                            budget_);
  for (const auto& o : frame.observations)
    if (!factory_->ValidMeasurement(o)) return false;
  if (diagnostics) {
    *diagnostics = {};
    diagnostics->inputs = static_cast<int>(frame.observations.size());
  }
  if (frame.observations.size() < 15) return false;
  const CameraPose original_pose = frame.pose;
  const auto original_observations = frame.observations;
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2d> pixels;
  for (const auto& feature : frame.observations) {
    const auto& point = points.at(feature.point).position;
    object.emplace_back(point.x(), point.y(), point.z());
    pixels.emplace_back(feature.pixel.x, feature.pixel.y);
  }
  cv::Mat translation(3, 1, CV_64F), vector, inliers;
  // Initialize each RANSAC hypothesis independently. OpenCV's iterative
  // extrinsic-guess path can return a pose inconsistent with its own inliers
  // in close-range scenes. Ceres performs the subsequent nonlinear refinement.
  const bool solved = cv::solvePnPRansac(
      object, pixels, camera_.Matrix(), cv::Mat(), vector, translation, false,
      200, 1.5, .999, inliers, cv::SOLVEPNP_EPNP);
  if (diagnostics) diagnostics->ransac_inliers = inliers.rows;
  if (!solved || inliers.rows < 15) return false;
  frame.pose = PnPPose(vector, translation);
  std::vector<Observation> accepted;
  for (int row = 0; row < inliers.rows; ++row)
    accepted.push_back(frame.observations[inliers.at<int>(row)]);
  if (!HasPnPSupport(camera_, frame.pose, accepted, points)) {
    if (HasPriorSupport(*factory_, original_pose, accepted, points)) {
      frame.pose = original_pose;
    } else {
      // One independent fit on the identical reported consensus is the only
      // fallback when the caller's input pose is unusable or unsupported.
      object.clear();
      pixels.clear();
      for (const auto& observation : accepted) {
        const auto& point = points.at(observation.point).position;
        object.emplace_back(point.x(), point.y(), point.z());
        pixels.emplace_back(observation.pixel.x, observation.pixel.y);
      }
      if (!cv::solvePnP(object, pixels, camera_.Matrix(), cv::Mat(), vector,
                        translation, false, cv::SOLVEPNP_ITERATIVE))
        return false;
      frame.pose = PnPPose(vector, translation);
      if (!HasPnPSupport(camera_, frame.pose, accepted, points)) return false;
    }
  }
  frame.observations = std::move(accepted);
  OptimizePoseImpl(*factory_, frame.pose, frame.observations, points,
                   budget_.pose_iterations);
  accepted.clear();
  for (const auto& observation : original_observations)
    if (factory_->Inlier(frame.pose, observation, points[observation.point],
                         2.5))
      accepted.push_back(observation);
  frame.observations = std::move(accepted);
  const auto& features = frame.observations;
  if (diagnostics)
    diagnostics->refined_inliers = static_cast<int>(features.size());
  if (features.size() < 15) return false;
  OptimizePoseImpl(*factory_, frame.pose, frame.observations, points,
                   budget_.pose_refine_iterations);
  return frame.pose.rotation.allFinite() && frame.pose.translation.allFinite();
}

bool StereoOptimizer::Bundle(
    std::vector<StereoFrame>& frames, std::vector<Landmark>& points,
    const std::vector<int>& keyframes, int window, int iterations,
    const std::function<void()>& checkpoint, BundleTiming* timing,
    std::optional<std::chrono::steady_clock::time_point> deadline) const {
  using Clock = std::chrono::steady_clock;
  const auto elapsed_ms = [](Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start)
        .count();
  };
  if (timing) *timing = {};
  if (keyframes.size() < 2 || iterations <= 0) return false;
  const auto build_started = timing ? Clock::now() : Clock::time_point{};
  const auto budget_expired = [&] {
    if (!deadline || Clock::now() < *deadline) return false;
    if (timing) timing->build_ms = elapsed_ms(build_started);
    return true;
  };
  if (budget_expired()) return false;
  const int begin = std::max(0, static_cast<int>(keyframes.size()) - window);
  std::unordered_map<int, int> slot_of_point;
  std::vector<int> slot_points;
  std::vector<Vector3> positions;
  std::vector<std::vector<std::pair<int, Observation>>> features(
      keyframes.size());
  // The window keyframes take free pose blocks and contribute observations.
  for (size_t i = begin; i < keyframes.size(); ++i) {
    if (budget_expired()) return false;
    const auto& frame = frames[keyframes[i]];
    for (const auto& feature : frame.observations) {
      const auto [it, inserted] = slot_of_point.emplace(
          feature.point, static_cast<int>(positions.size()));
      if (inserted) {
        slot_points.push_back(feature.point);
        positions.push_back(points[feature.point].position);
      }
      features[i].emplace_back(it->second, feature);
    }
  }
  // Older keyframes stay constant and constrain only the shared points.
  for (int i = 0; i < begin; ++i) {
    if (budget_expired()) return false;
    const auto& frame = frames[keyframes[i]];
    for (const auto& feature : frame.observations) {
      const auto it = slot_of_point.find(feature.point);
      if (it == slot_of_point.end()) continue;
      features[i].emplace_back(it->second, feature);
    }
  }
  WindowBundleData data;
  data.poses.reserve(keyframes.size());
  for (int keyframe : keyframes) data.poses.push_back(frames[keyframe].pose);
  data.features = std::move(features);
  data.positions = std::move(positions);
  data.fixed_count = begin + 1;
  const double window_build_ms = timing ? elapsed_ms(build_started) : 0;
  const auto result =
      SolveWindowBundle(*factory_, data, iterations, checkpoint, deadline);
  if (timing) {
    *timing = result.timing;
    timing->build_ms += window_build_ms;
  }
  if (!result.usable) throw std::runtime_error(result.error);
  if (!result.timing.solver_started) return false;
  const auto postprocess_started =
      timing ? std::chrono::steady_clock::now()
             : std::chrono::steady_clock::time_point{};
  bool changed = false;
  for (size_t i = begin; i < keyframes.size(); ++i) {
    auto& pose = frames[keyframes[i]].pose;
    changed |= pose.rotation != data.poses[i].rotation ||
               pose.translation != data.poses[i].translation;
    pose = data.poses[i];
  }
  for (size_t slot = 0; slot < slot_points.size(); ++slot) {
    auto& position = points[slot_points[slot]].position;
    changed |= position != data.positions[slot];
    position = data.positions[slot];
  }
  for (size_t i = begin; i < keyframes.size(); ++i) {
    auto& frame = frames[keyframes[i]];
    auto& mask = result.keep_mask[i];
    auto& features = frame.observations;
    const auto before = features.size();
    features.erase(std::remove_if(features.begin(), features.end(),
                                  [&](const Observation& feature) {
                                    const auto it = mask.find(feature.point);
                                    return it != mask.end() && !it->second;
                                  }),
                   features.end());
    changed |= features.size() != before;
  }
  if (timing) timing->postprocess_ms += elapsed_ms(postprocess_started);
  return changed;
}

}  // namespace keyframe
