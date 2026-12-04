#ifndef VSLAM_KEYFRAME_PINHOLE_CAMERA_H_
#define VSLAM_KEYFRAME_PINHOLE_CAMERA_H_
#include <ceres/jet.h>

#include <cmath>
#include <limits>

#include "extras/vslam_keyframe_localization/camera_model.h"
namespace keyframe {
class PinholeCamera final : public CameraModel {
 public:
  explicit PinholeCamera(const CameraCalibration& calibration);
  int width() const override { return calibration_.width; }
  int height() const override { return calibration_.height; }
  double theta_max() const override { return std::atan(radius_limit_); }
  CameraCalibration calibration() const override { return calibration_; }
  bool project(const Eigen::Vector3d&, Eigen::Vector2d&) const override;
  bool unproject(const Eigen::Vector2d&, Eigen::Vector3d&) const override;
  bool ProjectWithJacobian(const Eigen::Vector3d&, Eigen::Vector2d&,
                           Eigen::Matrix<double, 2, 3>&) const override;
  template <typename T>
  bool Project(const T* p, T* uv) const {
    using ceres::IsFinite;
    if (!IsFinite(p[0]) || !IsFinite(p[1]) || !IsFinite(p[2]) || !(p[2] > T(0)))
      return false;
    T x = p[0] / p[2], y = p[1] / p[2], xd = x, yd = y;
    if (!IsFinite(x) || !IsFinite(y)) return false;
    if (std::isfinite(radius_limit_)) {
      const T nx = x / T(radius_limit_), ny = y / T(radius_limit_);
      if (!(nx * nx + ny * ny < T(1))) return false;
    }
    if (!calibration_.distortion.empty()) {
      const auto& k = calibration_.distortion;
      T r = x * x + y * y, radial = T(1) + T(k[0]) * r + T(k[1]) * r * r;
      xd = x * radial + T(2 * k[2]) * x * y + T(k[3]) * (r + T(2) * x * x);
      yd = y * radial + T(k[2]) * (r + T(2) * y * y) + T(2 * k[3]) * x * y;
    }
    const auto& i = calibration_.intrinsics;
    uv[0] = T(i[0]) * xd + T(i[2]);
    uv[1] = T(i[1]) * yd + T(i[3]);
    return IsFinite(uv[0]) && IsFinite(uv[1]);
  }

 private:
  CameraCalibration calibration_;
  double radius_limit_ = std::numeric_limits<double>::infinity();
};
}  // namespace keyframe
#endif
