#include <ceres/ceres.h>

#include <algorithm>
#include <cmath>
#include <opencv2/calib3d.hpp>

#include "extras/vslam_keyframe_localization/bundle_solver_internal.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
namespace keyframe {
namespace {
bool OptimizePose(const StereoFactorFactory& costs, StereoFrame& frame,
                  const std::vector<Landmark>& points, int iterations) {
  Variables variables(frame.pose);
  ceres::Problem problem;
  for (const auto& observation : frame.observations) {
    double* point =
        const_cast<double*>(points.at(observation.point).position.data());
    problem.AddResidualBlock(costs.MakeCost(observation).release(),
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
  CameraPose candidate = variables.Pose();
  if (!candidate.rotation.allFinite() || !candidate.translation.allFinite())
    return false;
  frame.pose = candidate;
  return true;
}
}  // namespace
bool TrackModelPixels(const StereoFactorFactory& costs, StereoFrame& frame,
                      const std::vector<Landmark>& points, const Camera&,
                      PoseDiagnostics* diagnostics, TrackingBudget budget) {
  if (diagnostics) {
    *diagnostics = {};
    diagnostics->inputs = static_cast<int>(frame.observations.size());
  }
  if (frame.observations.size() < 15) return false;
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2d> pixels;
  for (const auto& feature : frame.observations) {
    Vector3 bearing;
    if (feature.point < 0 ||
        static_cast<size_t>(feature.point) >= points.size() ||
        !points[feature.point].position.allFinite() ||
        !costs.ValidateMeasurement(feature, &bearing))
      return false;
    if (bearing.z() <= 1e-6) continue;
    const auto& point = points.at(feature.point).position;
    object.emplace_back(point.x(), point.y(), point.z());
    pixels.emplace_back(bearing.x() / bearing.z(), bearing.y() / bearing.z());
  }
  StereoFrame staged = frame;
  bool solved = false;
  cv::Mat rotation, translation, vector, inliers;
  if (object.size() >= 15) {
    const Camera& camera = costs.geometry()->workingModel()->nominalCamera();
    solved = cv::solvePnPRansac(object, pixels, cv::Mat::eye(3, 3, CV_64F),
                                cv::Mat(), vector, translation, false, 200,
                                1.5 / std::max(camera.fx, camera.fy), .999,
                                inliers, cv::SOLVEPNP_EPNP);
    if (diagnostics) diagnostics->ransac_inliers = inliers.rows;
  }
  auto accepted = [&](const CameraPose& pose) {
    std::vector<Observation> out;
    for (const auto& o : frame.observations)
      if (costs.InlierForValidatedMeasurement(pose, o, points.at(o.point), 2.5))
        out.push_back(o);
    return out;
  };
  auto best = accepted(frame.pose);
  if (solved && inliers.rows >= 15) {
    cv::Rodrigues(vector, rotation);
    CameraPose hypothesis;
    for (int row = 0; row < 3; ++row) {
      hypothesis.translation[row] = translation.at<double>(row);
      for (int col = 0; col < 3; ++col)
        hypothesis.rotation(row, col) = rotation.at<double>(row, col);
    }
    auto candidate = accepted(hypothesis);
    if (candidate.size() > best.size()) {
      staged.pose = hypothesis;
      best = std::move(candidate);
    }
  }
  if (best.size() < 15 && object.size() >= 15) {
    // Normalized EPNP consensus can have fewer actual stereo supports than
    // reported left-image inliers. Try one independent fit before giving up;
    // the original noise/weight support gate still decides whether to use it.
    try {
      if (cv::solvePnP(object, pixels, cv::Mat::eye(3, 3, CV_64F), cv::Mat(),
                       vector, translation, false, cv::SOLVEPNP_ITERATIVE)) {
        cv::Rodrigues(vector, rotation);
        CameraPose hypothesis;
        for (int row = 0; row < 3; ++row) {
          hypothesis.translation[row] = translation.at<double>(row);
          for (int col = 0; col < 3; ++col)
            hypothesis.rotation(row, col) = rotation.at<double>(row, col);
        }
        if (hypothesis.rotation.allFinite() &&
            hypothesis.translation.allFinite() &&
            (hypothesis.rotation.transpose() * hypothesis.rotation -
             Matrix3::Identity())
                    .norm() <= 1e-6 &&
            std::abs(hypothesis.rotation.determinant() - 1) <= 1e-6) {
          auto candidate = accepted(hypothesis);
          if (candidate.size() >= 15) {
            staged.pose = hypothesis;
            best = std::move(candidate);
          }
        }
      }
    } catch (const cv::Exception&) {
      // Degenerate optional recovery must not change the caller's frame.
      return false;
    }
  }
  if (best.size() < 15) return false;
  staged.observations = std::move(best);
  if (!OptimizePose(costs, staged, points, budget.pose_iterations))
    return false;
  staged.observations = accepted(staged.pose);
  if (diagnostics)
    diagnostics->refined_inliers = static_cast<int>(staged.observations.size());
  if (staged.observations.size() < 15 ||
      !OptimizePose(costs, staged, points, budget.pose_refine_iterations))
    return false;
  staged.observations = accepted(staged.pose);
  if (staged.observations.size() < 15) return false;
  frame = std::move(staged);
  return true;
}
}  // namespace keyframe
