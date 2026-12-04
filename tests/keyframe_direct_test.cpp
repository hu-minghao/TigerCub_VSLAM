#include <ceres/ceres.h>

#include <cmath>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/stereo_direct.h"
#include "extras/vslam_keyframe_localization/stereo_direct_residuals.h"
namespace {
void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
void JointMetricRecovery() {
  using namespace keyframe;
  const Camera camera{400, 400, 320, 240, .1};
  cv::Mat image(480, 640, CV_8U);
  cv::RNG random(423);
  random.fill(image, cv::RNG::UNIFORM, 30, 210);
  cv::GaussianBlur(image, image, {5, 5}, .9);
  std::vector<StereoImages> images(3);
  std::vector<StereoFrame> frames(3);
  std::vector<Landmark> points;
  for (int y = 60; y < 420; y += 40)
    for (int x = 60; x < 580; x += 40)
      points.push_back({Vector3((x - 320) * .01, (y - 240) * .01, 4)});
  for (int i = 0; i < 3; ++i) {
    const cv::Mat shift = (cv::Mat_<double>(2, 3) << 1, 0, -3 * i, 0, 1, 0);
    cv::warpAffine(image, images[i].left, shift, image.size(),
                   cv::INTER_LINEAR);
    frames[i].id = i;
    frames[i].keyframe = true;
    frames[i].pose.translation.x() = -.03 * i * 1.1;
    for (size_t j = 0; j < points.size(); ++j) {
      const auto& p = points[j].position;
      const float u = camera.fx * (p.x() - .03 * i) / p.z() + camera.cx;
      const float v = camera.fy * p.y() / p.z() + camera.cy;
      frames[i].observations.push_back({static_cast<int>(j), {u, v}, u - 10});
    }
  }
  for (auto& point : points) point.position *= 1.1;
  PhotometricBundle(camera).Optimize(
      frames, points, {0, 1, 2}, [&](int i) { return images[i]; }, 50);
  Check(frames[0].pose.Center().norm() == 0,
        "Joint photometric BA must preserve the fixed world gauge");
  Check((frames[2].pose.Center() - Vector3(.06, 0, 0)).norm() < 1e-4,
        "Joint poses and inverse depths must recover stereo metric scale");
  for (const auto& point : points)
    Check(std::abs(point.position.z() - 4) < 1e-3,
          "Stereo depth must prevent the direct scale ambiguity");
  double intensity = 0;
  Check(!direct::Sample(image, -1., 20., intensity),
        "A patch outside the image cannot create a valid photometric factor");
  using Jet = ceres::Jet<double, 1>;
  Jet u(100.25), v(100.3), value;
  u.v[0] = 1;
  Check(direct::Sample(image, u, v, value),
        "Valid image samples must be differentiable");
  double plus, minus;
  direct::Sample(image, 100.25 + 1e-5, 100.3, plus);
  direct::Sample(image, 100.25 - 1e-5, 100.3, minus);
  Check(std::abs(value.v[0] - (plus - minus) / 2e-5) < 1e-5,
        "Image interpolation derivatives must agree with finite differences");
}
}  // namespace
int main() {
  try {
    JointMetricRecovery();
    std::cout
        << "Joint photometric poses, inverse depths and interpolation passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
