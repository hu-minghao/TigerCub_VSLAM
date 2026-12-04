#ifndef VSLAM_KEYFRAME_OBSERVATION_CONTRACT_H_
#define VSLAM_KEYFRAME_OBSERVATION_CONTRACT_H_
#include <array>
#include <optional>

#include "extras/vslam_keyframe_localization/image_geometry.h"
#include "extras/vslam_keyframe_localization/observation_noise.h"
#include "extras/vslam_keyframe_localization/stereo_model_context.h"
namespace keyframe {
using SessionId = uint64_t;
using TrackId = uint64_t;
using MeasurementId = uint64_t;
using ObservationGroupId = uint64_t;
SessionId NewObservationSession();
enum class StereoFactorKind { kRectifiedStereo, kModelPixel };
class StereoObservationGeometry {
 public:
  StereoObservationGeometry(Camera legacy_camera,
                            std::shared_ptr<const StereoModelContext> physical,
                            std::shared_ptr<const StereoModelContext> working,
                            ImageGeometry left, ImageGeometry right);
  const Camera& camera() const { return camera_; }
  const std::shared_ptr<const StereoModelContext>& physicalModel() const {
    return physical_;
  }
  const std::shared_ptr<const StereoModelContext>& workingModel() const {
    return working_;
  }
  const ImageGeometry& left() const { return left_; }
  const ImageGeometry& right() const { return right_; }
  StereoFactorKind kind() const {
    return left_.domain() == MeasurementDomain::kRawSensorPixel
               ? StereoFactorKind::kModelPixel
               : StereoFactorKind::kRectifiedStereo;
  }

 private:
  Camera camera_;
  std::shared_ptr<const StereoModelContext> physical_, working_;
  ImageGeometry left_, right_;
};
struct ObservationBinding {
  SessionId session;
  int frame;
  int64_t timestamp;
  ObservationGroupId group;
  TrackId track;
  std::array<MeasurementId, 2> measurements;
  std::array<double, 2> exposure_seconds;
  std::shared_ptr<const StereoObservationGeometry> geometry;
  std::shared_ptr<const ObservationNoise> noise;
};
enum class SourcePixelProvenance { kRawIdentity, kDerivedFromWorking };
struct SourcePixelEstimate {
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
  Eigen::Matrix2d jacobian = Eigen::Matrix2d::Zero();
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  std::string calibration_version;
  SourcePixelProvenance provenance = SourcePixelProvenance::kRawIdentity;
};
struct BearingEstimate {
  Eigen::Vector3d direction = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 3, 2> jacobian = Eigen::Matrix<double, 3, 2>::Zero();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
};
struct CameraPixelMeasurement {
  MeasurementId id;
  CameraId camera_id;
  std::string geometry_id, calibration_version;
  MeasurementDomain domain;
  int64_t timestamp;
  double exposure_seconds;
  CameraId source_camera_id;
  Eigen::Vector2d pixel;
  uint8_t valid_components;
  uint8_t factor_components = 0;
  std::optional<Eigen::Matrix2d> covariance;
  double u_variance = 0;
  std::optional<SourcePixelEstimate> source;
  std::optional<BearingEstimate> bearing;
};
struct StereoMeasurementGroup {
  SessionId session;
  int frame;
  ObservationGroupId group;
  TrackId track;
  std::optional<int> landmark;
  std::vector<CameraPixelMeasurement> measurements;
  StereoFactorKind kind;
  double sqrt_information;
  std::string noise_version;
  int residual_dimension;
  int effective_dof = 0;
};
class ObservationPublisher {
 public:
  ObservationPublisher(
      SessionId session,
      std::shared_ptr<const StereoObservationGeometry> geometry,
      std::shared_ptr<const ObservationNoise> noise = {});
  void Stamp(StereoFrame& frame, double left_exposure_seconds = 0,
             double right_exposure_seconds = 0);

 private:
  SessionId session_;
  std::shared_ptr<const StereoObservationGeometry> geometry_;
  std::shared_ptr<const ObservationNoise> noise_;
};
// Validates binding and measured components without constructing derivatives or
// mapping to the source image. Throws invalid_argument on an invalid contract.
void ValidateObservationMeasurement(const Observation& observation);
StereoMeasurementGroup DescribeObservation(const Observation& observation);
}  // namespace keyframe
#endif
