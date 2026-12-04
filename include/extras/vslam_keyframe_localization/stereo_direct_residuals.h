#ifndef VSLAM_EXTRAS_STEREO_DIRECT_RESIDUALS_H_
#define VSLAM_EXTRAS_STEREO_DIRECT_RESIDUALS_H_
#include <ceres/jet.h>
#include <ceres/rotation.h>

#include <array>
#include <cmath>

#include "extras/vslam_keyframe_localization/euroc.h"
namespace keyframe {
namespace direct {
inline double Scalar(double value) { return value; }
template <class T, int N>
double Scalar(const ceres::Jet<T, N>& value) {
  return Scalar(value.a);
}
template <class T>
bool Sample(const cv::Mat& image, const T& u, const T& v, T& value) {
  const double x = Scalar(u), y = Scalar(v);
  if (!std::isfinite(x) || !std::isfinite(y) || x < 1 || y < 1 ||
      x >= image.cols - 2 || y >= image.rows - 2)
    return false;
  const int ix = static_cast<int>(x), iy = static_cast<int>(y);
  const T a = u - T(ix), b = v - T(iy);
  value = (T(1) - b) * ((T(1) - a) * T(image.at<unsigned char>(iy, ix)) +
                        a * T(image.at<unsigned char>(iy, ix + 1))) +
          b * ((T(1) - a) * T(image.at<unsigned char>(iy + 1, ix)) +
               a * T(image.at<unsigned char>(iy + 1, ix + 1)));
  return true;
}
// State: world-to-rectified-camera angle-axis/translation, log gain, offset.
template <class T>
bool Project(const Camera& camera, const cv::Point2f& pixel, int dx, int dy,
             const T* host, const T* target, const T* inverse_depth,
             T* result) {
  if (Scalar(inverse_depth[0]) <= 0) return false;
  T local[3] = {T((pixel.x + dx - camera.cx) / camera.fx) / inverse_depth[0],
                T((pixel.y + dy - camera.cy) / camera.fy) / inverse_depth[0],
                T(1) / inverse_depth[0]};
  T inverse[3], shifted[3], world[3], point[3];
  for (int k = 0; k < 3; ++k) {
    inverse[k] = -host[k];
    shifted[k] = local[k] - host[k + 3];
  }
  ceres::AngleAxisRotatePoint(inverse, shifted, world);
  ceres::AngleAxisRotatePoint(target, world, point);
  for (int k = 0; k < 3; ++k) point[k] += target[k + 3];
  if (Scalar(point[2]) <= .1) return false;
  result[0] = T(camera.fx) * point[0] / point[2] + T(camera.cx);
  result[1] = T(camera.fy) * point[1] / point[2] + T(camera.cy);
  result[2] = result[0] - T(camera.fx * camera.baseline) / point[2];
  return true;
}
struct Reprojection {
  Camera camera;
  Observation host, target;
  template <class T>
  bool operator()(const T* a, const T* b, const T* rho, T* residual) const {
    T pixel[3];
    if (!Project(camera, host.pixel, 0, 0, a, b, rho, pixel)) return false;
    residual[0] = (pixel[0] - T(target.pixel.x)) * T(target.weight / .5);
    residual[1] = (pixel[1] - T(target.pixel.y)) * T(target.weight / .5);
    residual[2] = (pixel[2] - T(target.right)) * T(target.weight / .5);
    return true;
  }
};
struct StereoDepth {
  double disparity, baseline_fx;
  template <class T>
  bool operator()(const T* rho, T* residual) const {
    residual[0] = (T(baseline_fx) * rho[0] - T(disparity)) / T(.5);
    return true;
  }
};
constexpr std::array<std::array<int, 2>, 8> kPattern = {
    {{0, 0}, {-2, 0}, {2, 0}, {0, -2}, {0, 2}, {-2, -2}, {2, 2}, {-2, 2}}};
struct Patch {
  Camera camera;
  cv::Point2f pixel;
  cv::Mat target;
  std::array<double, 8> intensities;
  template <class T>
  bool operator()(const T* a, const T* b, const T* rho, T* residual) const {
    const T gain = exp(b[6] - a[6]);
    for (int k = 0; k < 8; ++k) {
      T projected[3], intensity;
      if (!Project(camera, pixel, kPattern[k][0], kPattern[k][1], a, b, rho,
                   projected) ||
          !Sample(target, projected[0], projected[1], intensity))
        return false;
      // Sparse samples from one patch are correlated; the conservative 10-DN
      // scale and robust patch loss prevent overconfident pixel counting.
      residual[k] =
          (intensity - b[7] - gain * (T(intensities[k]) - a[7])) / T(10);
    }
    return true;
  }
};
struct BrightnessPrior {
  template <class T>
  bool operator()(const T* state, T* residual) const {
    residual[0] = state[6] / T(.2);
    residual[1] = state[7] / T(20);
    return true;
  }
};
}  // namespace direct
}  // namespace keyframe
#endif
