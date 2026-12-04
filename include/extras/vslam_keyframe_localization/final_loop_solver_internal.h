#ifndef VSLAM_EXTRAS_FINAL_LOOP_SOLVER_INTERNAL_H_
#define VSLAM_EXTRAS_FINAL_LOOP_SOLVER_INTERNAL_H_

#include <ceres/rotation.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>

#include "extras/vslam_keyframe_localization/bundle_solver_internal.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"
#include "extras/vslam_keyframe_localization/stereo_pose_graph.h"

namespace keyframe {

inline std::array<double, 6> FinalLoopSqrtInformation(
    const StereoPoseGraphEdge& edge) {
  std::array<double, 6> result;
  for (size_t i = 0; i < result.size(); ++i)
    result[i] =
        edge.information_diagonal
            ? std::sqrt((*edge.information_diagonal)[i])
            : 1 / (i < 3 ? edge.translation_sigma_m : edge.rotation_sigma_rad);
  return result;
}

// Existing stereo factors use an angle-axis world-to-camera pose. Evaluate
// the graph convention T_a_from_b on the same parameter blocks.
class FinalLoopPoseResidual {
 public:
  explicit FinalLoopPoseResidual(const StereoPoseGraphEdge& edge)
      : translation_(edge.measurement.translation),
        information_(FinalLoopSqrtInformation(edge)) {
    const Eigen::Quaterniond inverse(edge.measurement.rotation.transpose());
    inverse_rotation_ = {inverse.w(), inverse.x(), inverse.y(), inverse.z()};
  }

  template <typename T>
  bool operator()(const T* a, const T* b, T* residual) const {
    const T inverse_b[3] = {-b[0], -b[1], -b[2]};
    const T negative_translation[3] = {-b[3], -b[4], -b[5]};
    T center_b[3], translation[3];
    ceres::AngleAxisRotatePoint(inverse_b, negative_translation, center_b);
    ceres::AngleAxisRotatePoint(a, center_b, translation);
    for (int i = 0; i < 3; ++i)
      residual[i] =
          (translation[i] + a[i + 3] - T(translation_[i])) * T(information_[i]);

    T rotation_a[4], rotation_b_inverse[4], predicted[4], error[4], axis[3];
    ceres::AngleAxisToQuaternion(a, rotation_a);
    ceres::AngleAxisToQuaternion(inverse_b, rotation_b_inverse);
    ceres::QuaternionProduct(rotation_a, rotation_b_inverse, predicted);
    const T inverse_measurement[4] = {
        T(inverse_rotation_[0]), T(inverse_rotation_[1]),
        T(inverse_rotation_[2]), T(inverse_rotation_[3])};
    ceres::QuaternionProduct(inverse_measurement, predicted, error);
    if (error[0] < T(0))
      for (auto& value : error) value = -value;
    ceres::QuaternionToAngleAxis(error, axis);
    for (int i = 0; i < 3; ++i)
      residual[i + 3] = axis[i] * T(information_[i + 3]);
    return true;
  }

 private:
  Vector3 translation_;
  std::array<double, 6> information_;
  std::array<double, 4> inverse_rotation_{};
};

// The verified graph distributes long-range corrections. Anchor each joint
// pose to that estimate in metric center and relative rotation coordinates so
// densely repeated short-range pixels cannot reshape the full trajectory.
class FinalLoopPosePrior {
 public:
  explicit FinalLoopPosePrior(const CameraPose& pose) : center_(pose.Center()) {
    const Eigen::Quaterniond inverse(pose.rotation.transpose());
    inverse_rotation_ = {inverse.w(), inverse.x(), inverse.y(), inverse.z()};
  }

  template <typename T>
  bool operator()(const T* pose, T* residual) const {
    const T inverse[3] = {-pose[0], -pose[1], -pose[2]};
    const T translation[3] = {-pose[3], -pose[4], -pose[5]};
    T center[3], rotation[4], difference[4], axis[3];
    ceres::AngleAxisRotatePoint(inverse, translation, center);
    ceres::AngleAxisToQuaternion(pose, rotation);
    const T target_inverse[4] = {
        T(inverse_rotation_[0]), T(inverse_rotation_[1]),
        T(inverse_rotation_[2]), T(inverse_rotation_[3])};
    ceres::QuaternionProduct(target_inverse, rotation, difference);
    if (difference[0] < T(0))
      for (auto& value : difference) value = -value;
    ceres::QuaternionToAngleAxis(difference, axis);
    for (int i = 0; i < 3; ++i) {
      residual[i] = (center[i] - T(center_[i])) / T(.0015);
      residual[i + 3] = axis[i] / T(.0008);
    }
    return true;
  }

 private:
  Vector3 center_;
  std::array<double, 4> inverse_rotation_{};
};

inline void AddFinalLoopPosePriors(ceres::Problem& problem,
                                   const std::vector<CameraPose>& initial,
                                   std::vector<Variables>& poses) {
  for (size_t i = 1; i < poses.size(); ++i) {
    auto* cost = new ceres::AutoDiffCostFunction<FinalLoopPosePrior, 6, 6>(
        new FinalLoopPosePrior(initial[i]));
    problem.AddResidualBlock(cost, nullptr, poses[i].data.data());
  }
}

inline bool FinalJointPoseUpdateValid(const std::vector<CameraPose>& graph,
                                      const std::vector<CameraPose>& refined) {
  for (size_t i = 1; i < graph.size(); ++i)
    if ((graph[i].Center() - refined[i].Center()).norm() > .006 ||
        Eigen::AngleAxisd(graph[i].rotation.transpose() * refined[i].rotation)
                .angle() > .004)
      return false;
  return true;
}

inline bool FinalCorrectionMagnitudeValid(
    const std::vector<CameraPose>& before,
    const std::vector<CameraPose>& after) {
  double path_length = 0;
  for (size_t i = 1; i < before.size(); ++i)
    path_length += (before[i].Center() - before[i - 1].Center()).norm();
  const double translation_limit = .5 + std::min(4.0, .05 * path_length);
  for (size_t i = 1; i < before.size(); ++i)
    if ((before[i].Center() - after[i].Center()).norm() > translation_limit ||
        Eigen::AngleAxisd(before[i].rotation.transpose() * after[i].rotation)
                .angle() > .35)
      return false;
  return true;
}

inline bool HasConsistentEndpointReprojection(
    const StereoFactorFactory& factory, const StereoFrame& reference,
    const StereoFrame& current, const Observation& match,
    const std::vector<Landmark>& points) {
  const auto first =
      std::find_if(reference.observations.begin(), reference.observations.end(),
                   [&](const auto& observation) {
                     return observation.point == match.point;
                   });
  const auto second =
      std::find_if(current.observations.begin(), current.observations.end(),
                   [&](const auto& observation) {
                     return observation.pixel == match.pixel &&
                            observation.right == match.right &&
                            observation.right_y == match.right_y;
                   });
  if (first == reference.observations.end() ||
      second == current.observations.end())
    return false;
  Landmark midpoint{
      .5 * (points[first->point].position + points[second->point].position)};
  if (!factory.Valid(reference.pose, *first, midpoint) ||
      !factory.Valid(current.pose, *second, midpoint))
    return false;
  const auto squared_residual = [&](const StereoFrame& frame,
                                    const Observation& measurement) {
    const Variables pose(frame.pose);
    const auto cost = factory.MakeCost(measurement);
    const double* parameters[] = {pose.data.data(), midpoint.position.data()};
    double residual[4]{};
    if (!cost->Evaluate(parameters, residual, nullptr))
      return std::numeric_limits<double>::infinity();
    double squared = 0;
    for (int i = 0; i < cost->num_residuals(); ++i)
      squared += residual[i] * residual[i];
    return squared;
  };
  // The graph-corrected seed may still carry local drift. Keep this
  // pre-fit gate looser than the tracking inlier test; held-out and
  // post-fit evidence separately validate the optimized measurement set.
  constexpr double kPreFitEndpointSquaredResidual = 100;
  return squared_residual(reference, *first) < kPreFitEndpointSquaredResidual &&
         squared_residual(current, *second) < kPreFitEndpointSquaredResidual;
}

// The archive stores immutable evidence. Rehydrate only in the candidate and
// resolve its historical landmark IDs through the online fusion state.
inline bool RestoreFinalLoopArchive(const std::vector<StereoFrame>& endpoints,
                                    const StereoMapFusion& fusion,
                                    std::vector<StereoFrame>& candidate) {
  std::set<int> restored;
  for (const auto& endpoint : endpoints) {
    if (endpoint.id < 0 ||
        static_cast<size_t>(endpoint.id) >= candidate.size() ||
        !restored.insert(endpoint.id).second)
      return false;
    auto& frame = candidate[endpoint.id];
    if (frame.id != endpoint.id || !frame.keyframe ||
        frame.timestamp != endpoint.timestamp || !frame.observations.empty())
      return false;
    frame.observations = endpoint.observations;
    fusion.Canonicalize(frame);
  }
  return true;
}

}  // namespace keyframe
#endif  // VSLAM_EXTRAS_FINAL_LOOP_SOLVER_INTERNAL_H_
