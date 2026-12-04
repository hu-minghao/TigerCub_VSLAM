#ifndef VSLAM_KEYFRAME_IMAGE_GEOMETRY_H_
#define VSLAM_KEYFRAME_IMAGE_GEOMETRY_H_

#include <cstdint>
#include <memory>
#include <string>

#include "extras/vslam_keyframe_localization/camera_model.h"

namespace keyframe {
using CameraId = std::uint32_t;
enum class MeasurementDomain { kRawSensorPixel, kRectifiedPixel };
struct ImageGeometrySpec {
  CameraId camera_id = 0, source_camera_id = 0;
  MeasurementDomain domain = MeasurementDomain::kRawSensorPixel;
  std::shared_ptr<const CameraModel> source_model, working_model;
  Eigen::Matrix3d source_from_working_rotation = Eigen::Matrix3d::Identity();
  std::string calibration_version, working_calibration_version;
  std::string processing_version;
};

// Geometry is fixed for an image stream; image buffers/remap tables live
// outside.
class ImageGeometry {
 public:
  explicit ImageGeometry(ImageGeometrySpec spec);
  CameraId cameraId() const { return spec_.camera_id; }
  CameraId sourceCameraId() const { return spec_.source_camera_id; }
  MeasurementDomain domain() const { return spec_.domain; }
  const CameraModel& sourceModel() const { return *spec_.source_model; }
  const CameraModel& workingModel() const { return *spec_.working_model; }
  const Eigen::Matrix3d& sourceFromWorkingRotation() const {
    return spec_.source_from_working_rotation;
  }
  int width() const { return spec_.working_model->width(); }
  int height() const { return spec_.working_model->height(); }
  const std::string& calibrationVersion() const {
    return spec_.calibration_version;
  }
  const std::string& workingCalibrationVersion() const {
    return spec_.working_calibration_version;
  }
  const std::string& id() const { return id_; }
  // Returns a derived source coordinate, not a second independent measurement.
  // False means either model cannot represent the ray or a pixel is out of
  // bounds.
  bool ToSourcePixel(const Eigen::Vector2d& working_pixel,
                     Eigen::Vector2d& derived_source_pixel) const;
  bool WorkingBearingWithJacobian(const Eigen::Vector2d& working_pixel,
                                  Eigen::Vector3d& bearing,
                                  Eigen::Matrix<double, 3, 2>& jacobian) const;
  bool ToSourcePixelWithJacobian(const Eigen::Vector2d& working_pixel,
                                 Eigen::Vector2d& source_pixel,
                                 Eigen::Matrix2d& jacobian) const;

 private:
  ImageGeometrySpec spec_;
  std::string id_;
};
}  // namespace keyframe
#endif
