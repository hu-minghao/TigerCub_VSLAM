#include <filesystem>
#include <fstream>
#include <iostream>
#include <locale>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "keyframe_test_locale.h"
#include "tiger_vslam/euroc.h"
#include "tiger_vslam/image_geometry.h"
#include "tiger_vslam/stereo_model_context.h"

namespace {
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
Eigen::Matrix4d CommonBody() {
  Eigen::Matrix4d body = Eigen::Matrix4d::Identity();
  body.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(.23, keyframe::Vector3::UnitZ()).toRotationMatrix();
  body.topRightCorner<3, 1>() = keyframe::Vector3(1.2, -.4, .7);
  return body;
}
void WriteCamera(const std::filesystem::path& root, int index,
                 const std::string& model) {
  const auto directory = root / (index ? "cam1" : "cam0");
  std::filesystem::create_directories(directory);
  std::ofstream(directory / "data.csv") << "1000000000,1000000000.png\n";
  Eigen::Matrix4d body = Eigen::Matrix4d::Identity();
  if (index) {
    body.topLeftCorner<3, 3>() =
        (Eigen::AngleAxisd(.01, keyframe::Vector3::UnitY()) *
         Eigen::AngleAxisd(.005, keyframe::Vector3::UnitZ()))
            .toRotationMatrix();
    body.topRightCorner<3, 1>() = keyframe::Vector3(.1, .002, -.001);
  }
  body = CommonBody() * body;
  std::filesystem::create_directories(directory / "data");
  cv::Mat image(480, 640, CV_8UC1);
  for (int row = 0; row < image.rows; ++row)
    for (int col = 0; col < image.cols; ++col)
      image.at<unsigned char>(row, col) =
          (col * 7 + row * 13 + index * 17 + ((row / 11 + col / 13) % 2) * 80) %
          256;
  Check(cv::imwrite((directory / "data/1000000000.png").string(), image),
        "fixture image write failed");
  std::ofstream stream(directory / "sensor.yaml");
  stream.precision(17);
  stream << "camera_model: pinhole\ndistortion_model: " << model
         << "\nintrinsics: [400,405,320,240]\n"
            "distortion_coefficients: [0.02,-0.005,0.0005,-0.0001]\n"
            "resolution: [640,480]\nT_BS:\n  data: [";
  for (int row = 0; row < 4; ++row)
    for (int col = 0; col < 4; ++col)
      stream << (row || col ? "," : "") << body(row, col);
  stream << "]\n";
}
void CheckPublishedGeometry(const keyframe::EurocReader& reader,
                            const std::filesystem::path& directory) {
  const cv::Mat k =
      (cv::Mat_<double>(3, 3) << 400, 0, 320, 0, 405, 240, 0, 0, 1);
  const cv::Mat d = (cv::Mat_<double>(4, 1) << .02, -.005, .0005, -.0001);
  Eigen::Matrix4d relative = Eigen::Matrix4d::Identity();
  relative.topLeftCorner<3, 3>() =
      (Eigen::AngleAxisd(.01, keyframe::Vector3::UnitY()) *
       Eigen::AngleAxisd(.005, keyframe::Vector3::UnitZ()))
          .toRotationMatrix();
  relative.topRightCorner<3, 1>() = keyframe::Vector3(.1, .002, -.001);
  const Eigen::Matrix4d right_from_left =
      (CommonBody() * relative).inverse() * CommonBody();
  cv::Mat rotation(3, 3, CV_64F), translation(3, 1, CV_64F);
  for (int row = 0; row < 3; ++row) {
    translation.at<double>(row) = right_from_left(row, 3);
    for (int col = 0; col < 3; ++col)
      rotation.at<double>(row, col) = right_from_left(row, col);
  }
  cv::Mat r0, r1, p0, p1, q;
  cv::stereoRectify(k, d, k, d, {640, 480}, rotation, translation, r0, r1, p0,
                    p1, q, cv::CALIB_ZERO_DISPARITY, 0);
  const auto& physical = *reader.physicalModel();
  const auto& working = *reader.rectifiedModel();
  Check(physical.bodyFromLeft().isApprox(CommonBody(), 1e-12) &&
            physical.bodyFromRight().isApprox(CommonBody() * relative, 1e-12),
        "physical body extrinsics lost");
  Check(reader.body_from_camera().isApprox(CommonBody(), 1e-12),
        "legacy body transform changed semantics");
  Eigen::Matrix4d virtual_from[2] = {Eigen::Matrix4d::Identity(),
                                     Eigen::Matrix4d::Identity()};
  for (int side = 0; side < 2; ++side)
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col)
        virtual_from[side](row, col) = (side ? r1 : r0).at<double>(col, row);
  Check(working.bodyFromLeft().isApprox(CommonBody() * virtual_from[0], 1e-12),
        "left virtual extrinsic rotation lost");
  Check(working.bodyFromRight().isApprox(
            CommonBody() * relative * virtual_from[1], 1e-12),
        "right virtual extrinsic rotation lost");
  Check(std::abs(working.rig().baseline() - reader.camera().baseline) < 1e-10,
        "context metric baseline mismatch");
  // Preserve the old numeric source: values still come directly from OpenCV P.
  Check(reader.camera().fx == p0.at<double>(0, 0) &&
            reader.camera().fy == p0.at<double>(1, 1) &&
            reader.camera().cx == p0.at<double>(0, 2) &&
            reader.camera().cy == p0.at<double>(1, 2) &&
            reader.camera().baseline ==
                -p1.at<double>(0, 3) / p1.at<double>(0, 0),
        "legacy Camera numeric assignments changed");
  const auto images = reader.Read(0);
  for (int side = 0; side < 2; ++side) {
    cv::Mat x, y, reference;
    cv::initUndistortRectifyMap(k, d, side ? r1 : r0, side ? p1 : p0,
                                {640, 480}, CV_32FC1, x, y);
    const auto raw = cv::imread(
        (directory / (side ? "cam1" : "cam0") / "data/1000000000.png").string(),
        cv::IMREAD_GRAYSCALE);
    cv::remap(raw, reference, x, y, cv::INTER_LINEAR);
    Check(cv::norm(reference, side ? images.right : images.left,
                   cv::NORM_INF) == 0,
          "reader remap differs from original OpenCV path");
    const auto& geometry =
        side ? reader.rightGeometry() : reader.leftGeometry();
    Check(
        geometry.cameraId() == static_cast<keyframe::CameraId>(side + 2) &&
            geometry.sourceCameraId() == static_cast<keyframe::CameraId>(side),
        "physical/virtual camera IDs overlap");
    Check(geometry.domain() == keyframe::MeasurementDomain::kRectifiedPixel &&
              geometry.calibrationVersion() == physical.fingerprint() &&
              geometry.workingCalibrationVersion() == working.fingerprint(),
          "image context provenance mismatch");
  }
  {
    keyframe_test::GroupedNumericLocale grouped;
    const keyframe::EurocReader localized(directory);
    Check(localized.leftGeometry().id() == reader.leftGeometry().id() &&
              localized.rightGeometry().id() == reader.rightGeometry().id(),
          "reader processing identity depends on locale");
  }
  const keyframe::EurocReader same(directory);
  Check(same.leftGeometry().id() == reader.leftGeometry().id() &&
            same.rightGeometry().id() == reader.rightGeometry().id(),
        "reader processing identity unstable");
}
void PinholeRoundTrip(const std::filesystem::path& directory) {
  WriteCamera(directory, 0, "radial-tangential");
  WriteCamera(directory, 1, "radial-tangential");
  const keyframe::EurocReader reader(directory);
  CheckPublishedGeometry(reader, directory);
  const auto camera = reader.camera();
  Check(std::abs(camera.baseline - keyframe::Vector3(.1, .002, -.001).norm()) <
            1e-10,
        "Both camera models must preserve the metric stereo baseline");
  const cv::Mat k =
      (cv::Mat_<double>(3, 3) << 400, 0, 320, 0, 405, 240, 0, 0, 1);
  const cv::Mat d = (cv::Mat_<double>(4, 1) << .02, -.005, .0005, -.0001);
  const std::vector<cv::Point3d> points{
      {.8, -.3, 2.5}, {-1.2, .6, 3}, {.1, .3, 2}};
  std::vector<cv::Point2d> raw, rectified;
  cv::projectPoints(points, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), k, d, raw);
  cv::Mat rotation(3, 3, CV_64F);
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      rotation.at<double>(row, col) = reader.rectification()(row, col);
  cv::undistortPoints(raw, rectified, k, d, rotation, camera.Matrix());
  for (size_t i = 0; i < points.size(); ++i) {
    Eigen::Vector2d mapped, physical_pixel;
    Check(reader.leftGeometry().ToSourcePixel({rectified[i].x, rectified[i].y},
                                              mapped) &&
              (mapped - Eigen::Vector2d(raw[i].x, raw[i].y)).norm() < 1e-6,
          "left source mapping differs from OpenCV");
    const auto& p = points[i];
    Check(reader.physicalModel()->rig().ProjectLeft({p.x, p.y, p.z},
                                                    physical_pixel) &&
              (physical_pixel - Eigen::Vector2d(raw[i].x, raw[i].y)).norm() <
                  1e-6,
          "physical left model differs from OpenCV");
    const keyframe::Vector3 local =
        reader.rectification() * keyframe::Vector3(p.x, p.y, p.z);
    const cv::Point2d expected(camera.fx * local.x() / local.z() + camera.cx,
                               camera.fy * local.y() / local.z() + camera.cy);
    Check(cv::norm(expected - rectified[i]) < 1e-6,
          "Rectification must invert the selected physical distortion model");
  }
  const keyframe::Matrix3 right_rotation =
      (Eigen::AngleAxisd(.01, keyframe::Vector3::UnitY()) *
       Eigen::AngleAxisd(.005, keyframe::Vector3::UnitZ()))
          .toRotationMatrix();
  cv::Mat right_rectification(3, 3, CV_64F);
  const keyframe::Matrix3 right_to_rectified =
      reader.rectification() * right_rotation;
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      right_rectification.at<double>(row, col) = right_to_rectified(row, col);
  std::vector<cv::Point3d> right_points;
  for (const auto& p : points) {
    const keyframe::Vector3 point =
        right_rotation.transpose() *
        (keyframe::Vector3(p.x, p.y, p.z) - keyframe::Vector3(.1, .002, -.001));
    right_points.emplace_back(point.x(), point.y(), point.z());
  }
  std::vector<cv::Point2d> right_raw, right_rectified;
  cv::projectPoints(right_points, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), k, d,
                    right_raw);
  cv::undistortPoints(right_raw, right_rectified, k, d, right_rectification,
                      camera.Matrix());
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& p = points[i];
    Eigen::Vector2d mapped, physical_pixel, virtual_pixel;
    Check(
        reader.rightGeometry().ToSourcePixel(
            {right_rectified[i].x, right_rectified[i].y}, mapped) &&
            (mapped - Eigen::Vector2d(right_raw[i].x, right_raw[i].y)).norm() <
                1e-6,
        "right source mapping differs from OpenCV");
    Check(reader.physicalModel()->rig().ProjectRight({p.x, p.y, p.z},
                                                     physical_pixel) &&
              (physical_pixel - Eigen::Vector2d(right_raw[i].x, right_raw[i].y))
                      .norm() < 1e-6,
          "physical right model differs from OpenCV");
    const keyframe::Vector3 virtual_point =
        reader.rectification() * keyframe::Vector3(p.x, p.y, p.z);
    Check(reader.rectifiedModel()->rig().ProjectRight(virtual_point,
                                                      virtual_pixel) &&
              (virtual_pixel -
               Eigen::Vector2d(right_rectified[i].x, right_rectified[i].y))
                      .norm() < 1e-6,
          "virtual right model differs from OpenCV");
    const double depth =
        (reader.rectification() * keyframe::Vector3(p.x, p.y, p.z)).z();
    Check(std::abs(rectified[i].y - right_rectified[i].y) < 1e-6,
          "Both physical cameras must rectify onto the same epipolar row");
    Check(std::abs(rectified[i].x - right_rectified[i].x -
                   camera.fx * camera.baseline / depth) < 1e-6,
          "Rectified disparity must recover metric depth with correct sign");
  }
  WriteCamera(directory, 1, "equidistant");
  bool rejected = false;
  try {
    keyframe::EurocReader mixed(directory);
  } catch (const std::runtime_error&) {
    rejected = true;
  }
  Check(rejected, "Mixed stereo distortion models must be rejected explicitly");
}
void FisheyeRawAndRejection(const std::filesystem::path& directory) {
  using namespace keyframe;
  for (const auto& models :
       {std::make_pair("equidistant", "equidistant"),
        std::make_pair("equidistant", "radial-tangential"),
        std::make_pair("radial-tangential", "equidistant")}) {
    WriteCamera(directory, 0, models.first);
    WriteCamera(directory, 1, models.second);
    bool rejected = false;
    try {
      EurocReader unsupported(directory, StereoImageMode::kRectified);
    } catch (const std::runtime_error& error) {
      const std::string message = error.what();
      rejected = message.find("fisheye") != std::string::npos &&
                 message.find("raw") != std::string::npos;
    }
    Check(rejected,
          "Explicit fisheye rectification must reject with raw-mode guidance");
  }
  WriteCamera(directory, 0, "equidistant");
  WriteCamera(directory, 1, "equidistant");
  bool invalid_mode = false;
  try {
    EurocReader invalid(directory, static_cast<StereoImageMode>(-1));
  } catch (const std::invalid_argument& error) {
    invalid_mode =
        std::string(error.what()).find("image mode") != std::string::npos;
  }
  Check(invalid_mode, "Invalid image mode must reject before rectification");
  EurocReader reader(directory, StereoImageMode::kRawModel);
  Check(reader.model() == reader.physicalModel() && !reader.rectifiedModel() &&
            reader.rectification().isIdentity() &&
            reader.body_from_camera().isApprox(CommonBody()),
        "Fisheye raw must retain physical camera frame without virtual model");
  const auto images = reader.Read(0);
  const cv::Mat k =
      (cv::Mat_<double>(3, 3) << 400, 0, 320, 0, 405, 240, 0, 0, 1);
  const cv::Mat d = (cv::Mat_<double>(4, 1) << .02, -.005, .0005, -.0001);
  const std::vector<Vector3> points{{.8, -.3, 2.5}, {-1.2, .6, 3}, {.1, .3, 2}};
  const auto& rig = reader.physicalModel()->rig();
  for (int side = 0; side < 2; ++side) {
    const auto& geometry =
        side ? reader.rightGeometry() : reader.leftGeometry();
    Check(geometry.domain() == MeasurementDomain::kRawSensorPixel &&
              geometry.cameraId() == static_cast<CameraId>(side) &&
              geometry.sourceCameraId() == static_cast<CameraId>(side) &&
              geometry.sourceFromWorkingRotation().isIdentity() &&
              geometry.workingModel().calibration().projection ==
                  CameraProjection::kKannalaBrandt4 &&
              geometry.calibrationVersion() ==
                  reader.physicalModel()->fingerprint() &&
              geometry.workingCalibrationVersion() ==
                  geometry.calibrationVersion(),
          "Fisheye raw geometry must retain physical model and provenance");
    const auto original = cv::imread(
        (directory / (side ? "cam1" : "cam0") / "data/1000000000.png").string(),
        cv::IMREAD_UNCHANGED);
    Check(cv::norm(original, side ? images.right : images.left, cv::NORM_INF) ==
              0,
          "Fisheye raw images must retain original sensor pixels");
    std::vector<cv::Point3d> local;
    for (const auto& point : points) {
      const Vector3 p =
          side ? rig.rotation() * point + rig.translation() : point;
      local.emplace_back(p.x(), p.y(), p.z());
    }
    std::vector<cv::Point2d> expected;
    cv::fisheye::projectPoints(local, expected, cv::Vec3d(0, 0, 0),
                               cv::Vec3d(0, 0, 0), k, d);
    for (size_t i = 0; i < points.size(); ++i) {
      Eigen::Vector2d projected, source;
      Check((side ? rig.ProjectRight(points[i], projected)
                  : rig.ProjectLeft(points[i], projected)) &&
                (projected - Eigen::Vector2d(expected[i].x, expected[i].y))
                        .norm() < 1e-6,
            "Physical KB4 projection must agree with OpenCV projectPoints");
      Check(
          geometry.ToSourcePixel(projected, source) &&
              (source - projected).norm() < 1e-12,
          "Fisheye raw source mapping must be identity away from image center");
    }
  }
}
void MisalignedStereoLists(const std::filesystem::path& directory) {
  WriteCamera(directory, 0, "radial-tangential");
  WriteCamera(directory, 1, "radial-tangential");
  {
    std::ofstream stream(directory / "cam0/data.csv");
    stream << "999999999,999999999.png\n1000000000,1000000000.png\n";
  }
  const keyframe::EurocReader reader(directory);
  Check(reader.timestamps().size() == 1 &&
            reader.timestamps().front() == 1000000000,
        "misaligned stereo lists must intersect by timestamp");
  const auto images = reader.Read(0);
  Check(!images.left.empty() && !images.right.empty(),
        "intersected frame must load both images");
  {
    std::ofstream stream(directory / "cam0/data.csv");
    stream << "999999999,999999999.png\n";
    std::ofstream other(directory / "cam1/data.csv");
    other << "1000000000,1000000000.png\n";
  }
  bool rejected = false;
  try {
    keyframe::EurocReader no_common(directory);
  } catch (const std::runtime_error& error) {
    rejected = std::string(error.what()).find("no timestamps in common") !=
               std::string::npos;
  }
  Check(rejected, "empty stereo intersection must be rejected");
}
}  // namespace
int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("Expected fixture directory");
    cv::setNumThreads(1);
    FisheyeRawAndRejection(std::filesystem::path(argv[1]) / "equidistant");
    PinholeRoundTrip(std::filesystem::path(argv[1]) / "radtan");
    MisalignedStereoLists(std::filesystem::path(argv[1]) / "misaligned");
    std::cout
        << "Pinhole rectification and raw fisheye physical projection passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
