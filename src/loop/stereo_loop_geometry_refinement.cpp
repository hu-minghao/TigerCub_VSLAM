#include "extras/vslam_keyframe_localization/stereo_loop_geometry_refinement.h"

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <array>

#include "extras/vslam_keyframe_localization/camera_projection_cost.h"
#include "extras/vslam_keyframe_localization/stereo_model_context.h"

namespace keyframe::loop_geometry_internal {
namespace {
struct Variables {
  std::array<double, 6> data{};
  explicit Variables(const CameraPose& pose) {
    const Eigen::AngleAxisd angle(pose.rotation);
    const Vector3 axis_angle = angle.angle() * angle.axis();
    for (int i = 0; i < 3; ++i) {
      data[i] = axis_angle[i];
      data[i + 3] = pose.translation[i];
    }
  }
  CameraPose Pose() const {
    const Vector3 axis(data[0], data[1], data[2]);
    const double angle = axis.norm();
    const Matrix3 rotation =
        angle > 1e-12
            ? Eigen::AngleAxisd(angle, axis / angle).toRotationMatrix()
            : Matrix3::Identity();
    return {rotation, Vector3(data[3], data[4], data[5])};
  }
};

struct Projection {
  Camera camera;
  Matrix3 right_rotation = Matrix3::Identity();
  Vector3 right_translation = Vector3::Zero();
  std::shared_ptr<const CameraProjectionCost> left, right;

  Projection(Camera c, const std::shared_ptr<const StereoModelContext>& raw)
      : camera(c) {
    if (!raw) return;
    const auto& rig = raw->rig();
    right_rotation = rig.rotation();
    right_translation = rig.translation();
    left = std::make_shared<const CameraProjectionCost>(
        std::shared_ptr<const CameraModel>(raw, &rig.left()));
    right = std::make_shared<const CameraProjectionCost>(
        std::shared_ptr<const CameraModel>(raw, &rig.right()));
  }

  template <class T>
  bool Residual(const T* local, const Observation& observation,
                T* residual) const {
    T l[2], r[2];
    if (left) {
      T right_point[3];
      for (int i = 0; i < 3; ++i) {
        right_point[i] = T(right_translation[i]);
        for (int j = 0; j < 3; ++j)
          right_point[i] += T(right_rotation(i, j)) * local[j];
      }
      if (!(*left)(local, l) || !(*right)(right_point, r)) return false;
    } else {
      if (local[2] <= T(0)) return false;
      l[0] = T(camera.fx) * local[0] / local[2] + T(camera.cx);
      l[1] = T(camera.fy) * local[1] / local[2] + T(camera.cy);
      r[0] = l[0] - T(camera.fx * camera.baseline) / local[2];
      r[1] = l[1];
    }
    residual[0] = l[0] - T(observation.pixel.x);
    residual[1] = l[1] - T(observation.pixel.y);
    residual[2] = r[0] - T(observation.right);
    residual[3] = r[1] - T(observation.right_y);
    return true;
  }
};

struct StereoProjection {
  Projection projection;
  Observation observation;
  template <class T>
  bool operator()(const T* pose, const T* point, T* residual) const {
    T local[3];
    ceres::AngleAxisRotatePoint(pose, point, local);
    for (int i = 0; i < 3; ++i) local[i] += pose[i + 3];
    return projection.Residual(local, observation, residual);
  }
};

struct FourViewProjection {
  Projection projection;
  Observation reference;
  Observation current;
  template <class T>
  bool operator()(const T* pose, const T* reference_point,
                  const T* current_point, T* residual) const {
    T current_camera[3];
    ceres::AngleAxisRotatePoint(pose, reference_point, current_camera);
    for (int i = 0; i < 3; ++i) current_camera[i] += pose[i + 3];
    const T inverse_rotation[3] = {-pose[0], -pose[1], -pose[2]};
    T shifted[3], reference_camera[3];
    for (int i = 0; i < 3; ++i) shifted[i] = current_point[i] - pose[i + 3];
    ceres::AngleAxisRotatePoint(inverse_rotation, shifted, reference_camera);
    return projection.Residual(current_camera, current, residual) &&
           projection.Residual(reference_camera, reference, residual + 4);
  }
};

class Checkpoint : public ceres::IterationCallback {
 public:
  explicit Checkpoint(const std::function<void()>& callback)
      : callback_(callback) {}
  ceres::CallbackReturnType operator()(
      const ceres::IterationSummary&) override {
    if (callback_) callback_();
    return ceres::SOLVER_CONTINUE;
  }

 private:
  const std::function<void()>& callback_;
};
}  // namespace

RefinementResult RefineStereoPose(
    const Camera& camera, const std::vector<Vector3>& source_points,
    const std::vector<Observation>& observations, const CameraPose& initial,
    const std::function<void()>& checkpoint,
    const std::shared_ptr<const StereoModelContext>& raw) {
  if (source_points.size() < 4 || source_points.size() != observations.size())
    return {};
  Variables variables(initial);
  const Projection projection(camera, raw);
  ceres::Problem problem;
  for (size_t i = 0; i < source_points.size(); ++i) {
    double* point = const_cast<double*>(source_points[i].data());
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<StereoProjection, 4, 6, 3>(
            new StereoProjection{projection, observations[i]}),
        new ceres::HuberLoss(1.0), variables.data.data(), point);
    problem.SetParameterBlockConstant(point);
  }
  ceres::Solver::Options options;
  options.max_num_iterations = 20;
  options.linear_solver_type = ceres::DENSE_QR;
  options.num_threads = 1;
  Checkpoint callback(checkpoint);
  if (checkpoint) options.callbacks.push_back(&callback);
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  const CameraPose pose = variables.Pose();
  return summary.IsSolutionUsable() && pose.rotation.allFinite() &&
                 pose.translation.allFinite()
             ? RefinementResult{true, pose}
             : RefinementResult{};
}

RefinementResult RefineFourViewPose(
    const Camera& camera, const std::vector<Vector3>& reference_points,
    const std::vector<Observation>& reference_observations,
    const std::vector<Vector3>& current_points,
    const std::vector<Observation>& current_observations,
    const CameraPose& initial, const std::function<void()>& checkpoint,
    const std::shared_ptr<const StereoModelContext>& raw) {
  if (reference_points.size() < 4 ||
      reference_points.size() != reference_observations.size() ||
      reference_points.size() != current_points.size() ||
      reference_points.size() != current_observations.size())
    return {};
  Variables variables(initial);
  const Projection projection(camera, raw);
  ceres::Problem problem;
  for (size_t i = 0; i < reference_points.size(); ++i) {
    double* reference = const_cast<double*>(reference_points[i].data());
    double* current = const_cast<double*>(current_points[i].data());
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<FourViewProjection, 8, 6, 3, 3>(
            new FourViewProjection{projection, reference_observations[i],
                                   current_observations[i]}),
        new ceres::HuberLoss(1.0), variables.data.data(), reference, current);
    problem.SetParameterBlockConstant(reference);
    problem.SetParameterBlockConstant(current);
  }
  ceres::Solver::Options options;
  options.max_num_iterations = 30;
  options.linear_solver_type = ceres::DENSE_QR;
  options.num_threads = 1;
  Checkpoint callback(checkpoint);
  if (checkpoint) options.callbacks.push_back(&callback);
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  const CameraPose pose = variables.Pose();
  return summary.IsSolutionUsable() && pose.rotation.allFinite() &&
                 pose.translation.allFinite()
             ? RefinementResult{true, pose}
             : RefinementResult{};
}
}  // namespace keyframe::loop_geometry_internal
