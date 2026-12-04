#include <Eigen/Geometry>
#include <functional>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/image_geometry.h"

namespace {
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
void Invalid(const std::function<void()>& action) {
  try {
    action();
  } catch (const std::runtime_error&) {
    return;
  }
  throw std::runtime_error("invalid image geometry accepted");
}
keyframe::ImageGeometrySpec Spec() {
  using keyframe::CameraProjection;
  keyframe::ImageGeometrySpec s;
  s.camera_id = 2;
  s.source_camera_id = 0;
  s.domain = keyframe::MeasurementDomain::kRectifiedPixel;
  s.source_model = keyframe::MakeCameraModel({CameraProjection::kKannalaBrandt4,
                                              640,
                                              480,
                                              {400, 405, 320, 240},
                                              {.02, -.005, .0005, -.0001}});
  s.working_model = keyframe::MakeCameraModel(
      {CameraProjection::kPinhole, 640, 480, {400, 405, 320, 240}, {}});
  s.source_from_working_rotation =
      Eigen::AngleAxisd(-.04, Eigen::Vector3d::UnitY()).toRotationMatrix();
  s.calibration_version = "source-v1";
  s.working_calibration_version = "working-v1";
  s.processing_version = "rectify-v1";
  return s;
}
}  // namespace
int main() {
  using keyframe::ImageGeometry;
  using keyframe::MeasurementDomain;
  const auto spec = Spec();
  const ImageGeometry geometry(spec);
  const cv::Mat k =
      (cv::Mat_<double>(3, 3) << 400, 0, 320, 0, 405, 240, 0, 0, 1);
  const cv::Mat d = (cv::Mat_<double>(4, 1) << .02, -.005, .0005, -.0001);
  std::vector<cv::Point2d> raw, rectified;
  cv::fisheye::projectPoints(std::vector<cv::Point3d>{{.3, -.1, 2}}, raw,
                             cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), k, d);
  cv::Mat rotation(3, 3, CV_64F);
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      rotation.at<double>(row, col) =
          spec.source_from_working_rotation(col, row);
  cv::fisheye::undistortPoints(raw, rectified, k, d, rotation, k);
  Eigen::Vector2d source;
  Check(geometry.ToSourcePixel({rectified[0].x, rectified[0].y}, source),
        "rectified mapping failed");
  Check((source - Eigen::Vector2d(raw[0].x, raw[0].y)).norm() < 1e-6,
        "mapping differs from OpenCV");
  Check(geometry.cameraId() == 2 && geometry.sourceCameraId() == 0 &&
            geometry.width() == 640 && geometry.height() == 480,
        "working geometry dimensions/IDs");
  Check(geometry.id() == ImageGeometry(spec).id() && geometry.id().size() == 64,
        "stable processing identity");
  for (int change = 0; change < 6; ++change) {
    auto changed = spec;
    if (change == 0) changed.calibration_version += "2";
    if (change == 1) changed.working_calibration_version += "2";
    if (change == 2) changed.processing_version += "2";
    if (change == 3)
      changed.source_from_working_rotation =
          Eigen::AngleAxisd(.02, Eigen::Vector3d::UnitY()).toRotationMatrix();
    if (change == 4) {
      auto c = spec.source_model->calibration();
      c.distortion[0] += .001;
      changed.source_model = keyframe::MakeCameraModel(c);
    }
    if (change == 5) changed.camera_id = 3;
    Check(ImageGeometry(changed).id() != geometry.id(),
          "different mapping shares identity");
  }
  auto raw_spec = spec;
  raw_spec.camera_id = raw_spec.source_camera_id;
  raw_spec.domain = MeasurementDomain::kRawSensorPixel;
  raw_spec.working_model = raw_spec.source_model;
  raw_spec.working_calibration_version = raw_spec.calibration_version;
  raw_spec.source_from_working_rotation.setIdentity();
  const ImageGeometry raw_geometry(raw_spec);
  Check(raw_geometry.ToSourcePixel({300, 220}, source) &&
            (source - Eigen::Vector2d(300, 220)).norm() < 1e-10,
        "raw identity mapping");
  for (const Eigen::Vector2d pixel :
       {Eigen::Vector2d(0, 220), Eigen::Vector2d(320, 0), Eigen::Vector2d(0, 0),
        Eigen::Vector2d(639, 479)}) {
    Check(raw_geometry.ToSourcePixel(pixel, source) &&
              (source.array() == pixel.array()).all(),
          "raw boundary identity must be exact");
  }
  for (int change = 0; change < 4; ++change) {
    auto invalid = raw_spec;
    if (change == 0) ++invalid.camera_id;
    if (change == 1) invalid.working_calibration_version += "2";
    if (change == 2) invalid.working_model = spec.working_model;
    if (change == 3)
      invalid.source_from_working_rotation = spec.source_from_working_rotation;
    Invalid([&] { ImageGeometry bad(invalid); });
  }
  for (int change = 0; change < 7; ++change) {
    auto invalid = spec;
    if (change == 0) invalid.source_model.reset();
    if (change == 1) invalid.working_model.reset();
    if (change == 2) invalid.source_from_working_rotation(0, 0) = 2;
    if (change == 3) invalid.calibration_version.clear();
    if (change == 4) invalid.working_calibration_version.clear();
    if (change == 5) invalid.processing_version.clear();
    if (change == 6) invalid.working_model = spec.source_model;
    Invalid([&] { ImageGeometry bad(invalid); });
  }
  for (const Eigen::Vector2d pixel :
       {Eigen::Vector2d(-1, 0), Eigen::Vector2d(640, 0),
        Eigen::Vector2d(0, 480),
        Eigen::Vector2d(std::numeric_limits<double>::quiet_NaN(), 1),
        Eigen::Vector2d(1, std::numeric_limits<double>::infinity())})
    Check(!geometry.ToSourcePixel(pixel, source),
          "invalid input pixel accepted");
  auto outside = spec;
  outside.source_from_working_rotation =
      Eigen::AngleAxisd(1.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
  Check(!ImageGeometry(outside).ToSourcePixel({320, 240}, source),
        "out-of-source bounds accepted");
  auto bounded = raw_spec;
  auto calibration = spec.source_model->calibration();
  calibration.distortion = {-1, 0, 0, 0};
  bounded.source_model = bounded.working_model =
      keyframe::MakeCameraModel(calibration);
  Check(!ImageGeometry(bounded).ToSourcePixel({639, 240}, source),
        "noninvertible raw pixel accepted");
}
