#ifndef VSLAM_EXTRAS_FISHEYE_CAMERA_MODEL_H_
#define VSLAM_EXTRAS_FISHEYE_CAMERA_MODEL_H_
#include <ceres/jet.h>

#include <Eigen/Core>
#include <cmath>

#include "extras/vslam_keyframe_localization/camera_model.h"
namespace keyframe {
namespace fisheye {
using CameraModel = ::keyframe::CameraModel;
class KannalaBrandt4 final : public CameraModel {
 public:
  struct Params {
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double k1 = 0, k2 = 0, k3 = 0, k4 = 0;
    int width = 0, height = 0;
  };
  explicit KannalaBrandt4(const Params& params);
  const Params& params() const { return params_; }
  int width() const override { return params_.width; }
  int height() const override { return params_.height; }
  double theta_max() const override { return theta_max_; }
  double radius_max() const { return radius_max_; }
  bool project(const Eigen::Vector3d& point,
               Eigen::Vector2d& pixel) const override;
  bool unproject(const Eigen::Vector2d& pixel,
                 Eigen::Vector3d& bearing) const override;
  bool ProjectWithJacobian(const Eigen::Vector3d&, Eigen::Vector2d&,
                           Eigen::Matrix<double, 2, 3>&) const override;
  CameraCalibration calibration() const override;
  template <typename T>
  bool Project(const T* point, T* pixel) const {
    using ceres::IsFinite;
    using std::abs;
    using std::atan2;
    using std::sqrt;
    if (!IsFinite(point[0]) || !IsFinite(point[1]) || !IsFinite(point[2]))
      return false;
    // Projection depends on direction. Scale before squaring to preserve it
    // for large/small finite inputs, including the Jet chain derivatives.
    T scale = abs(point[0]);
    if (abs(point[1]) > scale) scale = abs(point[1]);
    if (abs(point[2]) > scale) scale = abs(point[2]);
    if (!(scale > T(0))) return false;
    const T x = point[0] / scale, y = point[1] / scale, z = point[2] / scale;
    const T r2 = x * x + y * y;
    if (r2 == T(0)) {
      if (!(z > T(0))) return false;
      pixel[0] = T(params_.cx) + T(params_.fx) * x / z;
      pixel[1] = T(params_.cy) + T(params_.fy) * y / z;
      return IsFinite(pixel[0]) && IsFinite(pixel[1]);
    }
    const T r = sqrt(r2), theta = atan2(r, z);
    if (!(theta < T(theta_max_))) return false;
    const T t2 = theta * theta;
    const T d =
        theta *
        (T(1) + t2 * (T(params_.k1) +
                      t2 * (T(params_.k2) +
                            t2 * (T(params_.k3) + t2 * T(params_.k4)))));
    pixel[0] = T(params_.cx) + T(params_.fx) * d * x / r;
    pixel[1] = T(params_.cy) + T(params_.fy) * d * y / r;
    return IsFinite(pixel[0]) && IsFinite(pixel[1]);
  }

 private:
  double Polynomial(double theta) const;
  Params params_;
  double theta_max_ = 0, radius_max_ = 0;
};
}  // namespace fisheye
}  // namespace keyframe
#endif
