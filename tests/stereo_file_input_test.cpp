#include <fstream>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <stdexcept>

#include "tiger_vslam/stereo_input.h"

namespace {
void Check(bool condition, const char* reason) {
  if (!condition) throw std::runtime_error(reason);
}

template <typename Function>
void ExpectRejection(Function operation) {
  try {
    operation();
  } catch (const std::exception&) {
    return;
  }
  throw std::runtime_error("Invalid file input was accepted");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("Expected fixture path");
    namespace fs = std::filesystem;
    using namespace keyframe;
    const fs::path root(argv[1]);
    const auto left = root / "left";
    const auto right = root / "right";
    fs::create_directories(left);
    fs::create_directories(right);
    const auto calibration = root / "camera.yaml";
    {
      std::ofstream yaml(calibration);
      yaml << R"(version: 1
cam0:
  model: equidistant
  resolution: [32, 24]
  intrinsics: [15, 15, 16, 12]
  distortion: [0, 0, 0, 0]
cam1:
  model: equidistant
  resolution: [32, 24]
  intrinsics: [15, 15, 16, 12]
  distortion: [0, 0, 0, 0]
T_body_from_cam0:
  - [1, 0, 0, 0]
  - [0, 1, 0, 0]
  - [0, 0, 1, 0]
  - [0, 0, 0, 1]
T_body_from_cam1: [1, 0, 0, 0.12, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
)";
    }
    for (const auto& directory : {left, right}) {
      Check(cv::imwrite((directory / "001.png").string(),
                        cv::Mat(24, 32, CV_16UC1, cv::Scalar(0xabcd))),
            "Cannot create 16-bit fixture");
      Check(cv::imwrite((directory / "002.png").string(),
                        cv::Mat(24, 32, CV_8UC1, cv::Scalar(19))),
            "Cannot create 8-bit fixture");
    }
    const auto rig = LoadStereoCalibration(calibration);
    Check(rig.body_from_left.isIdentity() && rig.body_from_right(0, 3) == .12,
          "Four matrix rows and the existing flat transform must both load");
    const auto indexed = OpenStereoFolders({left, right, {}, 20}, rig);
    Check(indexed.imageMode() == StereoImageMode::kRawModel,
          "Equidistant calibration must preserve raw pixels");
    Check(indexed.timestamps() == std::vector<int64_t>({0, 50000000}),
          "File FPS timestamps are incorrect");
    Check(indexed.Read(1).left.at<unsigned char>(0, 0) == 19 &&
              indexed.Read(0).right.at<unsigned char>(0, 0) == 0xab &&
              indexed.Read(1).right.at<unsigned char>(0, 0) == 19,
          "Out-of-order reads must retain the image index and pixel domain");

    const auto csv = root / "timestamps.csv";
    {
      std::ofstream timestamps(csv);
      timestamps << "timestamp_ns,filename\n123,002.png\n654,001.png\n";
    }
    const auto explicit_time = OpenStereoFolders({left, right, csv}, rig);
    Check(explicit_time.timestamps() == std::vector<int64_t>({123, 654}) &&
              explicit_time.Read(0).right.at<unsigned char>(0, 0) == 19,
          "Explicit timestamps must preserve the supplied row order");
    ExpectRejection([&] { OpenStereoFolders({left, right, csv, 20}, rig); });
    {
      std::ofstream timestamps(csv);
      timestamps << "654,002.png\n123,001.png\n";
    }
    ExpectRejection([&] { OpenStereoFolders({left, right, csv}, rig); });
    auto bad_rig = rig;
    bad_rig.body_from_right = bad_rig.body_from_left;
    ExpectRejection([&] { OpenStereoFolders({left, right, {}, 20}, bad_rig); });
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
