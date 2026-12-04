#include "extras/vslam_keyframe_localization/camera_projection_cost.h"

#include <ceres/autodiff_cost_function.h>
#include <ceres/rotation.h>
#include <ceres/sized_cost_function.h>

#include <cmath>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/stereo_model_context.h"

namespace keyframe {
namespace {
class Projection : public ceres::SizedCostFunction<2, 3> {
 public:
  explicit Projection(std::shared_ptr<const CameraModel> camera)
      : camera_(std::move(camera)) {
    if (!camera_) throw std::invalid_argument("null camera model");
  }
  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    const Eigen::Map<const Eigen::Vector3d> point(parameters[0]);
    Eigen::Vector2d pixel;
    if (jacobians && jacobians[0]) {
      Eigen::Matrix<double, 2, 3> jacobian;
      if (!camera_->ProjectWithJacobian(point, pixel, jacobian)) return false;
      Eigen::Map<Eigen::Matrix<double, 2, 3, Eigen::RowMajor>> result(
          jacobians[0]);
      result = jacobian;
    } else if (!camera_->project(point, pixel)) {
      return false;
    }
    Eigen::Map<Eigen::Vector2d> result(residuals);
    result = pixel;
    return true;
  }

 private:
  std::shared_ptr<const CameraModel> camera_;
};
}  // namespace
CameraProjectionCost::CameraProjectionCost(
    std::shared_ptr<const CameraModel> camera)
    : projection_(new Projection(std::move(camera))) {}
namespace {
template <bool Stereo>
struct Reprojection {
  std::shared_ptr<const CameraProjectionCost> left, right;
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;
  Observation observation;
  template <typename T>
  bool operator()(const T* pose, const T* point, T* residual) const {
    T local[3], pixel[2];
    ceres::AngleAxisRotatePoint(pose, point, local);
    for (int i = 0; i < 3; ++i) local[i] += pose[i + 3];
    if (!(*left)(local, pixel)) return false;
    residual[0] = T(observation.weight) * (pixel[0] - T(observation.pixel.x));
    residual[1] = T(observation.weight) * (pixel[1] - T(observation.pixel.y));
    if (Stereo) {
      T other[3];
      for (int i = 0; i < 3; ++i) {
        other[i] = T(translation[i]);
        for (int j = 0; j < 3; ++j) other[i] += T(rotation(i, j)) * local[j];
      }
      if (!(*right)(other, pixel)) return false;
      residual[2] = T(observation.weight) * (pixel[0] - T(observation.right));
      residual[3] = T(observation.weight) * (pixel[1] - T(observation.right_y));
    }
    return true;
  }
};
bool Normalize(const Observation& observation) {
  if (!std::isfinite(observation.pixel.x) ||
      !std::isfinite(observation.pixel.y) ||
      !std::isfinite(observation.right) ||
      !std::isfinite(observation.right_y) ||
      !std::isfinite(observation.weight) || observation.weight <= 0)
    return false;
  if (observation.right < 0 && observation.right_y >= 0) return false;
  if (observation.right >= 0 && observation.right_y < 0) return false;
  return true;
}
}  // namespace
StereoProjectionCosts::StereoProjectionCosts(
    std::shared_ptr<const StereoModelContext> context)
    : context_(std::move(context)) {
  if (!context_) throw std::invalid_argument("null stereo model context");
  left_ = std::make_shared<CameraProjectionCost>(
      std::shared_ptr<const CameraModel>(context_, &context_->rig().left()));
  right_ = std::make_shared<CameraProjectionCost>(
      std::shared_ptr<const CameraModel>(context_, &context_->rig().right()));
}
std::unique_ptr<ceres::CostFunction> StereoProjectionCosts::MakeCost(
    const Observation& input) const {
  Observation observation = input;
  if (!Normalize(observation))
    throw std::invalid_argument("invalid stereo observation");
  const auto& rig = context_->rig();
  if (observation.right >= 0)
    return std::unique_ptr<ceres::CostFunction>(
        new ceres::AutoDiffCostFunction<Reprojection<true>, 4, 6, 3>(
            new Reprojection<true>{left_, right_, rig.rotation(),
                                   rig.translation(), observation}));
  return std::unique_ptr<ceres::CostFunction>(
      new ceres::AutoDiffCostFunction<Reprojection<false>, 2, 6, 3>(
          new Reprojection<false>{left_, right_, rig.rotation(),
                                  rig.translation(), observation}));
}
bool StereoProjectionCosts::ValidMeasurement(const Observation& input) const {
  Observation observation = input;
  return Normalize(observation);
}
bool StereoProjectionCosts::Valid(const CameraPose& pose,
                                  const Observation& input,
                                  const Landmark& point) const {
  Observation observation = input;
  if (!Normalize(observation)) return false;
  const Eigen::Vector3d local = pose.Transform(point.position);
  Eigen::Vector2d pixel;
  return context_->rig().ProjectLeft(local, pixel) &&
         (observation.right < 0 || context_->rig().ProjectRight(local, pixel));
}
bool StereoProjectionCosts::Inlier(const CameraPose& pose,
                                   const Observation& input,
                                   const Landmark& point,
                                   double threshold) const {
  Observation observation = input;
  if (!std::isfinite(threshold) || threshold <= 0 || !Normalize(observation))
    return false;
  const Eigen::Vector3d local = pose.Transform(point.position);
  Eigen::Vector2d pixel;
  if (!context_->rig().ProjectLeft(local, pixel) ||
      (pixel - Eigen::Vector2d(observation.pixel.x, observation.pixel.y))
              .norm() >= threshold)
    return false;
  if (observation.right < 0) return true;
  return context_->rig().ProjectRight(local, pixel) &&
         (pixel - Eigen::Vector2d(observation.right, observation.right_y))
                 .norm() < threshold;
}
}  // namespace keyframe
