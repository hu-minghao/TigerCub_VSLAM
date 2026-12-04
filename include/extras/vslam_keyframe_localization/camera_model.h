#ifndef VSLAM_KEYFRAME_CAMERA_MODEL_H_
#define VSLAM_KEYFRAME_CAMERA_MODEL_H_
#include <Eigen/Core>
#include <memory>
#include <vector>
namespace keyframe {
enum class CameraProjection { kPinhole, kRadTan, kKannalaBrandt4 };
struct CameraCalibration {
  CameraProjection projection;
  int width, height;
  std::vector<double> intrinsics, distortion;
};
class CameraModel {
 public:
  virtual ~CameraModel() = default;
  virtual int width() const = 0;
  virtual int height() const = 0;
  virtual double theta_max() const = 0;
  virtual bool project(const Eigen::Vector3d&, Eigen::Vector2d&) const = 0;
  virtual bool unproject(const Eigen::Vector2d&, Eigen::Vector3d&) const = 0;
  virtual bool ProjectWithJacobian(const Eigen::Vector3d&, Eigen::Vector2d&,
                                   Eigen::Matrix<double, 2, 3>&) const = 0;
  virtual CameraCalibration calibration() const = 0;
};
std::shared_ptr<const CameraModel> MakeCameraModel(
    const CameraCalibration& calibration);
}  // namespace keyframe
#endif
