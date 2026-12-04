#include "extras/vslam_keyframe_localization/image_geometry.h"

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/sha256.h"

namespace keyframe {
namespace {
void StringRecord(std::ostream& out, const std::string& value) {
  out << value.size() << ':' << value << ' ';
}
void CalibrationRecord(std::ostream& out, const CameraCalibration& c) {
  out << static_cast<int>(c.projection) << ' ' << c.width << ' ' << c.height
      << ' ' << c.intrinsics.size() << ' ';
  for (double value : c.intrinsics) out << (value == 0 ? 0 : value) << ' ';
  out << c.distortion.size() << ' ';
  for (double value : c.distortion) out << (value == 0 ? 0 : value) << ' ';
}
bool SameCalibration(const CameraCalibration& a, const CameraCalibration& b) {
  return a.projection == b.projection && a.width == b.width &&
         a.height == b.height && a.intrinsics == b.intrinsics &&
         a.distortion == b.distortion;
}
bool InBounds(const Eigen::Vector2d& pixel, const CameraModel& model) {
  return pixel.allFinite() && pixel.x() >= 0 && pixel.y() >= 0 &&
         pixel.x() < model.width() && pixel.y() < model.height();
}
}  // namespace

ImageGeometry::ImageGeometry(ImageGeometrySpec spec) : spec_(std::move(spec)) {
  if (!spec_.source_model || !spec_.working_model ||
      spec_.calibration_version.empty() ||
      spec_.working_calibration_version.empty() ||
      spec_.processing_version.empty())
    throw std::runtime_error("Image geometry requires models and versions");
  const auto& rotation = spec_.source_from_working_rotation;
  if (!rotation.allFinite() ||
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() >
          1e-8 ||
      std::abs(rotation.determinant() - 1) > 1e-8)
    throw std::runtime_error("Invalid source-from-working rotation");
  const auto source = spec_.source_model->calibration();
  const auto working = spec_.working_model->calibration();
  if (spec_.domain == MeasurementDomain::kRawSensorPixel) {
    if (spec_.camera_id != spec_.source_camera_id ||
        spec_.calibration_version != spec_.working_calibration_version ||
        !SameCalibration(source, working) ||
        (rotation - Eigen::Matrix3d::Identity()).norm() > 1e-8)
      throw std::runtime_error(
          "Raw image geometry must preserve source identity");
  } else if (spec_.domain == MeasurementDomain::kRectifiedPixel) {
    if (spec_.camera_id == spec_.source_camera_id ||
        working.projection != CameraProjection::kPinhole ||
        !working.distortion.empty())
      throw std::runtime_error(
          "Rectified image requires a distinct pinhole view");
  } else {
    throw std::runtime_error("Unknown image measurement domain");
  }
  std::ostringstream record;
  record.imbue(std::locale::classic());
  record << std::setprecision(17) << "image-geometry-v1 "
         << static_cast<int>(spec_.domain) << ' ' << spec_.camera_id << ' '
         << spec_.source_camera_id << ' ';
  StringRecord(record, spec_.calibration_version);
  StringRecord(record, spec_.working_calibration_version);
  StringRecord(record, spec_.processing_version);
  CalibrationRecord(record, source);
  CalibrationRecord(record, working);
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col) {
      const double value = rotation(row, col);
      record << (value == 0 ? 0 : value) << ' ';
    }
  id_ = Sha256Bytes(record.str());
}

bool ImageGeometry::ToSourcePixel(const Eigen::Vector2d& working_pixel,
                                  Eigen::Vector2d& derived_source_pixel) const {
  if (!InBounds(working_pixel, *spec_.working_model)) return false;
  Eigen::Vector3d bearing;
  if (!spec_.working_model->unproject(working_pixel, bearing)) return false;
  if (spec_.domain == MeasurementDomain::kRawSensorPixel) {
    // Valid raw coordinates are already source coordinates. Reprojection can
    // introduce a negative rounding error at the image boundary.
    derived_source_pixel = working_pixel;
    return true;
  }
  Eigen::Vector2d source_pixel;
  if (!spec_.source_model->project(spec_.source_from_working_rotation * bearing,
                                   source_pixel) ||
      !InBounds(source_pixel, *spec_.source_model))
    return false;
  derived_source_pixel = source_pixel;
  return true;
}
bool ImageGeometry::WorkingBearingWithJacobian(
    const Eigen::Vector2d& pixel, Eigen::Vector3d& bearing,
    Eigen::Matrix<double, 3, 2>& jacobian) const {
  if (!InBounds(pixel, *spec_.working_model)) return false;
  Eigen::Vector3d ray;
  if (!spec_.working_model->unproject(pixel, ray) || !ray.allFinite() ||
      !(ray.stableNorm() > 0))
    return false;
  ray.normalize();
  Eigen::Matrix<double, 3, 2> tangent;
  tangent.col(0) = ray.unitOrthogonal();
  tangent.col(1) = ray.cross(tangent.col(0));
  Eigen::Vector2d projected;
  Eigen::Matrix<double, 2, 3> projection;
  if (!spec_.working_model->ProjectWithJacobian(ray, projected, projection) ||
      !projection.allFinite())
    return false;
  const Eigen::Matrix2d local = projection * tangent;
  const Eigen::FullPivLU<Eigen::Matrix2d> inverse(local);
  if (!local.allFinite() || !inverse.isInvertible()) return false;
  const Eigen::Matrix<double, 3, 2> derivative = tangent * inverse.inverse();
  if (!derivative.allFinite()) return false;
  bearing = ray;
  jacobian = derivative;
  return true;
}
bool ImageGeometry::ToSourcePixelWithJacobian(const Eigen::Vector2d& pixel,
                                              Eigen::Vector2d& source,
                                              Eigen::Matrix2d& jacobian) const {
  // Preserve the exact raw identity, including boundary pixels, without
  // requiring a projection derivative for a mapping whose derivative is I.
  if (spec_.domain == MeasurementDomain::kRawSensorPixel) {
    if (!ToSourcePixel(pixel, source)) return false;
    jacobian.setIdentity();
    return true;
  }
  Eigen::Vector3d bearing;
  Eigen::Matrix<double, 3, 2> derivative;
  if (!WorkingBearingWithJacobian(pixel, bearing, derivative)) return false;
  Eigen::Vector2d mapped;
  Eigen::Matrix<double, 2, 3> projection;
  if (!spec_.source_model->ProjectWithJacobian(
          spec_.source_from_working_rotation * bearing, mapped, projection) ||
      !InBounds(mapped, *spec_.source_model))
    return false;
  const Eigen::Matrix2d chain =
      projection * spec_.source_from_working_rotation * derivative;
  if (!chain.allFinite()) return false;
  source = mapped;
  jacobian = chain;
  return true;
}
}  // namespace keyframe
