#include "extras/vslam_keyframe_localization/pinhole_camera.h"

#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/polynomial_roots.h"
namespace keyframe {
PinholeCamera::PinholeCamera(const CameraCalibration& c) : calibration_(c) {
  if (c.width <= 0 || c.height <= 0 || c.intrinsics.size() != 4 ||
      !(c.intrinsics[0] > 0) || !(c.intrinsics[1] > 0) ||
      !((c.projection == CameraProjection::kPinhole && c.distortion.empty()) ||
        (c.projection == CameraProjection::kRadTan &&
         c.distortion.size() == 4)))
    throw std::invalid_argument("invalid pinhole calibration");
  for (double v : c.intrinsics)
    if (!std::isfinite(v)) throw std::invalid_argument("nonfinite intrinsics");
  for (double v : c.distortion)
    if (!std::isfinite(v)) throw std::invalid_argument("nonfinite distortion");
  if (!c.distortion.empty()) {
    const auto& k = c.distortion;
    const long double tangential =
        6 * std::hypot(static_cast<long double>(k[2]),
                       static_cast<long double>(k[3]));
    const long double upper = std::numeric_limits<double>::max();
    auto a =
        detail::PositivePolynomialRoots({1, -tangential, k[0], 0, k[1]}, upper);
    auto b = detail::PositivePolynomialRoots(
        {1, -tangential, 3.L * k[0], 0, 5.L * k[1]}, upper);
    long double limit = upper;
    if (!a.empty()) limit = std::min(limit, a.front());
    if (!b.empty()) limit = std::min(limit, b.front());
    if (!a.empty() || !b.empty()) {
      radius_limit_ = std::nextafter(static_cast<double>(limit), 0.0);
      if (!(radius_limit_ > 0))
        throw std::invalid_argument("invalid RadTan domain");
    }
  }
}
bool PinholeCamera::project(const Eigen::Vector3d& p,
                            Eigen::Vector2d& uv) const {
  return Project(p.data(), uv.data());
}
bool PinholeCamera::ProjectWithJacobian(const Eigen::Vector3d& p,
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
bool PinholeCamera::unproject(const Eigen::Vector2d& uv,
                              Eigen::Vector3d& ray) const {
  if (!uv.allFinite()) return false;
  const auto& i = calibration_.intrinsics;
  Eigen::Vector2d target((uv.x() - i[2]) / i[0], (uv.y() - i[3]) / i[1]),
      x = target;
  if (!target.allFinite() || !std::isfinite(target.stableNorm())) return false;
  if (std::isfinite(radius_limit_) && target.stableNorm() >= radius_limit_)
    x.setZero();
  for (int n = 0; n < 30; ++n) {
    Eigen::Vector3d p(x.x(), x.y(), 1);
    Eigen::Vector2d projected;
    Eigen::Matrix<double, 2, 3> j;
    if (!ProjectWithJacobian(p, projected, j)) return false;
    Eigen::Vector2d residual((projected.x() - uv.x()) / i[0],
                             (projected.y() - uv.y()) / i[1]);
    Eigen::Matrix2d a = j.leftCols<2>();
    a.row(0) /= i[0];
    a.row(1) /= i[1];
    double det = a.determinant();
    if (!std::isfinite(det) || det <= 1e-12) return false;
    if (residual.stableNorm() <= 1e-12 * (1 + target.stableNorm())) {
      const double norm = p.stableNorm();
      if (!std::isfinite(norm) || !(norm > 0)) return false;
      ray = p / norm;
      return ray.allFinite() && std::abs(ray.stableNorm() - 1) < 1e-12;
    }
    Eigen::Vector2d step = a.inverse() * residual;
    if (!step.allFinite()) return false;
    double scale = 1;
    bool improved = false;
    for (int k = 0; k < 20; ++k) {
      Eigen::Vector2d next = x - scale * step;
      Eigen::Vector3d q(next.x(), next.y(), 1);
      Eigen::Vector2d u;
      if (project(q, u)) {
        Eigen::Vector2d e((u.x() - uv.x()) / i[0], (u.y() - uv.y()) / i[1]);
        if (e.stableNorm() < residual.stableNorm()) {
          x = next;
          improved = true;
          break;
        }
      }
      scale *= .5;
    }
    if (!improved) return false;
  }
  return false;
}
}  // namespace keyframe
