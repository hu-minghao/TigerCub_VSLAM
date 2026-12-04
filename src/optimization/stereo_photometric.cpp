#include "extras/vslam_keyframe_localization/stereo_photometric.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace keyframe {
namespace {
double Sample(const cv::Mat& image, double x, double y) {
  const int ix = static_cast<int>(x), iy = static_cast<int>(y);
  const double a = x - ix, b = y - iy;
  const auto* row = image.ptr<unsigned char>(iy);
  const auto* next = image.ptr<unsigned char>(iy + 1);
  return (1 - b) * ((1 - a) * row[ix] + a * row[ix + 1]) +
         b * ((1 - a) * next[ix] + a * next[ix + 1]);
}
}  // namespace
bool StereoPhotometricRefiner::Refine(const StereoImages& images,
                                      const cv::Point2f& left,
                                      cv::Point2f& right,
                                      bool model_pixels) const {
  constexpr int radius = 5;
  if (left.x < 7 || left.y < 7 || left.x >= images.left.cols - 7 ||
      left.y >= images.left.rows - 7)
    return false;
  cv::Mat patch;
  cv::getRectSubPix(images.left, {11, 11}, left, patch, CV_32F);
  using Parameters = Eigen::Matrix<double, 6, 1>;
  Parameters p;
  p << right.x, right.y, 0, 0, 1, 0;
  const cv::Point2f original = right;
  double first_error = 0, last_error = 0;
  bool converged = false;
  for (int iteration = 0; iteration < 15; ++iteration) {
    Eigen::Matrix<double, 6, 6> h = Eigen::Matrix<double, 6, 6>::Zero();
    Parameters gradient = Parameters::Zero();
    double squared = 0;
    int used = 0;
    for (int y = -radius; y <= radius; ++y) {
      for (int x = -radius; x <= radius; ++x) {
        const double host = patch.at<float>(y + radius, x + radius);
        if (host < 5 || host > 250) continue;
        const double u = p[0] + (1 + p[2]) * x + p[3] * y, v = p[1] + y;
        if (!std::isfinite(u) || !std::isfinite(v) || u < 2 || v < 2 ||
            u >= images.right.cols - 3 || v >= images.right.rows - 3)
          return false;
        const double target = Sample(images.right, u, v);
        const double residual = (target - p[4] * host - p[5]) / 3;
        const double gx =
            (Sample(images.right, u + 1, v) - Sample(images.right, u - 1, v)) /
            6;
        const double gy =
            (Sample(images.right, u, v + 1) - Sample(images.right, u, v - 1)) /
            6;
        Parameters jacobian;
        jacobian << gx, gy, gx * x, gx * y, -host / 3, -1.0 / 3;
        const double weight =
            std::min(1.0, 3.0 / std::max(1e-9, std::abs(residual)));
        h.noalias() += weight * jacobian * jacobian.transpose();
        gradient.noalias() += weight * jacobian * residual;
        squared += residual * residual;
        ++used;
      }
    }
    if (used < 70 || h.topLeftCorner<2, 2>().determinant() < .01) return false;
    first_error = iteration == 0 ? squared / used : first_error;
    last_error = squared / used;
    // Keep rectified row regularization; raw matches use a 2D seed prior.
    for (int k = 2; k < 4; ++k) {
      h(k, k) += 16;
      gradient[k] += 16 * p[k];
    }
    if (model_pixels) {
      for (int k = 0; k < 2; ++k) {
        h(k, k) += 4;
        gradient[k] += 4 * (p[k] - (k == 0 ? original.x : original.y));
      }
    } else {
      h(1, 1) += 4;
      gradient[1] += 4 * (p[1] - left.y);
    }
    h.diagonal().array() += 1e-6;
    const Parameters step = h.ldlt().solve(-gradient);
    if (!step.allFinite() || step.head<2>().norm() > 1.5) return false;
    p += step;
    if (std::hypot(p[0] - original.x, p[1] - original.y) > 1.5 ||
        std::abs(p[2]) > .4 || std::abs(p[3]) > .4 || p[4] < .4 || p[4] > 2.5 ||
        std::abs(p[5]) > 80 || (!model_pixels && std::abs(p[1] - left.y) > .8))
      return false;
    if (step.head<2>().norm() < 1e-3 && step.segment<2>(2).norm() < 1e-3) {
      converged = true;
      break;
    }
  }
  if (!converged || !p.allFinite() || last_error > first_error ||
      last_error > 25 ||
      (!model_pixels && (left.x - p[0] <= .8 || left.x - p[0] >= 180)))
    return false;
  right = {static_cast<float>(p[0]), static_cast<float>(p[1])};
  return true;
}
}  // namespace keyframe
