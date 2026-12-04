#include "extras/vslam_keyframe_localization/fisheye/camera_model.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <vector>

#include "extras/vslam_keyframe_localization/polynomial_roots.h"
namespace keyframe {
namespace fisheye {
KannalaBrandt4::KannalaBrandt4(const Params& p) : params_(p) {
  const double values[] = {p.fx, p.fy, p.cx, p.cy, p.k1, p.k2, p.k3, p.k4};
  for (double v : values)
    if (!std::isfinite(v))
      throw std::runtime_error("Nonfinite KB4 calibration");
  if (!(p.fx > 0 && p.fy > 0 && p.width > 0 && p.height > 0))
    throw std::runtime_error("Invalid KB4 calibration");
  const double pi = std::acos(-1.0);
  auto roots = detail::PositivePolynomialRoots(
      {1, 3.L * p.k1, 5.L * p.k2, 7.L * p.k3, 9.L * p.k4},
      static_cast<long double>(pi) * pi);
  theta_max_ = roots.empty() ? pi : std::sqrt(roots.front());
  radius_max_ = std::max(p.fx, p.fy) * Polynomial(theta_max_);
  if (!(theta_max_ > 0 && std::isfinite(radius_max_) && radius_max_ > 0))
    throw std::runtime_error("Invalid KB4 domain");
}
double KannalaBrandt4::Polynomial(double t) const {
  double s = t * t;
  return t * (1 + s * (params_.k1 +
                       s * (params_.k2 + s * (params_.k3 + s * params_.k4))));
}
bool KannalaBrandt4::project(const Eigen::Vector3d& point,
                             Eigen::Vector2d& pixel) const {
  return Project(point.data(), pixel.data());
}
CameraCalibration KannalaBrandt4::calibration() const {
  return {CameraProjection::kKannalaBrandt4,
          params_.width,
          params_.height,
          {params_.fx, params_.fy, params_.cx, params_.cy},
          {params_.k1, params_.k2, params_.k3, params_.k4}};
}
bool KannalaBrandt4::ProjectWithJacobian(const Eigen::Vector3d& p,
                                         Eigen::Vector2d& uv,
                                         Eigen::Matrix<double, 2, 3>& j) const {
  using J = ceres::Jet<double, 3>;
  J x[3], y[2];
  for (int i = 0; i < 3; ++i) {
    x[i] = J(p[i]);
    x[i].v[i] = 1;
  }
  if (!Project(x, y)) return false;
  for (int i = 0; i < 2; ++i) {
    uv[i] = y[i].a;
    j.row(i) = y[i].v.transpose();
  }
  return j.allFinite();
}
bool KannalaBrandt4::unproject(const Eigen::Vector2d& pixel,
                               Eigen::Vector3d& bearing) const {
  if (!pixel.allFinite()) return false;
  double x = (pixel.x() - params_.cx) / params_.fx,
         y = (pixel.y() - params_.cy) / params_.fy;
  double radius = std::hypot(x, y);
  if (!std::isfinite(radius) || !(radius < Polynomial(theta_max_)))
    return false;
  if (radius == 0) {
    bearing = Eigen::Vector3d::UnitZ();
    return true;
  }
  double lo = 0, hi = theta_max_;
  for (int i = 0; i < 100; ++i) {
    double mid = (lo + hi) / 2;
    if (Polynomial(mid) < radius)
      lo = mid;
    else
      hi = mid;
  }
  double theta = (lo + hi) / 2;
  if (std::abs(Polynomial(theta) - radius) > 1e-12 * (1 + radius)) return false;
  double scale = std::sin(theta) / radius;
  bearing = Eigen::Vector3d(x * scale, y * scale, std::cos(theta));
  return bearing.allFinite();
}
}  // namespace fisheye
}  // namespace keyframe
