#ifndef VSLAM_TESTS_KEYFRAME_FRONTEND_FIXTURE_H_
#define VSLAM_TESTS_KEYFRAME_FRONTEND_FIXTURE_H_
#include <filesystem>
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/euroc.h"
namespace keyframe_test {
using keyframe::Vector3;
inline void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
inline void Fixture(const std::filesystem::path& root) {
  cv::Mat left(480, 640, CV_8U), right;
  cv::RNG rng(325);
  rng.fill(left, cv::RNG::UNIFORM, 20, 220);
  cv::GaussianBlur(left, left, {3, 3}, .7);
  Eigen::Matrix4d b = Eigen::Matrix4d::Identity();
  b.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(.008, Vector3::UnitY()).toRotationMatrix();
  b(0, 3) = .1;
  b(1, 3) = .05;
  const Eigen::Matrix3d rotation = b.topLeftCorner<3, 3>().transpose();
  const Vector3 translation = -rotation * b.topRightCorner<3, 1>();
  const Eigen::Matrix3d k =
      (Eigen::Matrix3d() << 350, 0, 320, 0, 350, 240, 0, 0, 1).finished();
  const Eigen::Matrix3d h =
      k * (rotation + translation * Vector3::UnitZ().transpose() / 2.5) *
      k.inverse();
  cv::Mat homography(3, 3, CV_64F);
  for (int y = 0; y < 3; ++y)
    for (int x = 0; x < 3; ++x) homography.at<double>(y, x) = h(y, x);
  cv::warpPerspective(left, right, homography, left.size());
  for (int side = 0; side < 2; ++side) {
    const auto dir = root / (side ? "cam1" : "cam0");
    std::filesystem::create_directories(dir / "data");
    std::ofstream list(dir / "data.csv"), exposure(dir / "exposure.csv");
    exposure << "# response: linear\n";
    std::ofstream yaml(dir / "sensor.yaml");
    yaml.precision(17);
    yaml
        << "camera_model: pinhole\ndistortion_model: radial-tangential\n"
           "intrinsics: [350,350,320,240]\ndistortion_coefficients: [0,0,0,0]\n"
           "resolution: [640,480]\nT_BS:\n  data: [";
    Eigen::Matrix4d pose = side ? b : Eigen::Matrix4d::Identity();
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) yaml << (r || c ? "," : "") << pose(r, c);
    yaml << "]\n";
    for (int id = 0; id < 6; ++id) {
      const auto name = std::to_string(1000000000LL + id * 50000000LL);
      list << name << ',' << name << ".png\n";
      exposure << name << ",10000000\n";
      Check(cv::imwrite((dir / "data" / (name + ".png")).string(),
                        side ? right : left),
            "image write");
    }
  }
}
}  // namespace keyframe_test
#endif
