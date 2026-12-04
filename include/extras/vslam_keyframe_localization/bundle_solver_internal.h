#ifndef VSLAM_EXTRAS_KEYFRAME_LOCALIZATION_BUNDLE_SOLVER_INTERNAL_H_
#define VSLAM_EXTRAS_KEYFRAME_LOCALIZATION_BUNDLE_SOLVER_INTERNAL_H_

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <array>
#include <cmath>
#include <functional>

#include "extras/vslam_keyframe_localization/euroc.h"

namespace keyframe {

// Shared between the inline frontend BA path and the background window
// solver; not part of the public pipeline API.
struct Variables {
  std::array<double, 6> data;
  explicit Variables(const CameraPose& pose) {
    const Eigen::AngleAxisd angle(pose.rotation);
    const Vector3 rotation = angle.angle() * angle.axis();
    for (int i = 0; i < 3; ++i) {
      data[i] = rotation[i];
      data[3 + i] = pose.translation[i];
    }
  }
  CameraPose Pose() const {
    const Vector3 axis(data[0], data[1], data[2]);
    const double angle = axis.norm();
    return {angle > 1e-12
                ? Eigen::AngleAxisd(angle, axis / angle).toRotationMatrix()
                : Matrix3::Identity(),
            Vector3(data[3], data[4], data[5])};
  }
};

struct Projection {
  Camera camera;
  Observation feature;
  template <class T>
  bool operator()(const T* pose, const T* point, T* residual) const {
    T local[3];
    ceres::AngleAxisRotatePoint(pose, point, local);
    for (int i = 0; i < 3; ++i) local[i] += pose[3 + i];
    const T z = local[2] > T(.01) ? local[2] : T(.01);
    const T u = T(camera.fx) * local[0] / z + T(camera.cx);
    residual[0] = u - T(feature.pixel.x);
    residual[1] =
        T(camera.fy) * local[1] / z + T(camera.cy) - T(feature.pixel.y);
    residual[2] = feature.right >= 0 ? u - T(camera.fx * camera.baseline) / z -
                                           T(feature.right)
                                     : T(0);
    for (int i = 0; i < 3; ++i) residual[i] *= T(feature.weight);
    return true;
  }
};

inline ceres::CostFunction* BundleCost(const Camera& camera,
                                       const Observation& observation) {
  return new ceres::AutoDiffCostFunction<Projection, 3, 6, 3>(
      new Projection{camera, observation});
}

inline bool BundleInlier(const Camera& camera, const CameraPose& pose,
                         const Observation& observation, const Landmark& point,
                         double threshold) {
  const Vector3 local = pose.Transform(point.position);
  if (!local.allFinite() || local.z() <= .05) return false;
  const double u = camera.fx * local.x() / local.z() + camera.cx,
               v = camera.fy * local.y() / local.z() + camera.cy;
  double squared = std::pow(u - observation.pixel.x, 2) +
                   std::pow(v - observation.pixel.y, 2);
  if (observation.right >= 0)
    squared += std::pow(
        u - camera.fx * camera.baseline / local.z() - observation.right, 2);
  return squared < threshold * threshold;
}

class BundleCheckpoint : public ceres::IterationCallback {
 public:
  explicit BundleCheckpoint(const std::function<void()>& callback)
      : callback_(callback) {}
  ceres::CallbackReturnType operator()(
      const ceres::IterationSummary&) override {
    callback_();
    return ceres::SOLVER_CONTINUE;
  }

 private:
  const std::function<void()>& callback_;
};

}  // namespace keyframe

#endif  // VSLAM_EXTRAS_KEYFRAME_LOCALIZATION_BUNDLE_SOLVER_INTERNAL_H_
