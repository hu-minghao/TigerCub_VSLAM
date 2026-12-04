#ifndef VSLAM_KEYFRAME_OBSERVATION_NOISE_H_
#define VSLAM_KEYFRAME_OBSERVATION_NOISE_H_

#include <Eigen/Core>
#include <array>
#include <memory>
#include <string>

namespace keyframe {
struct PixelNoiseConfig {
  double sigma_u = 1, sigma_v = 1, correlation = 0;
};
struct StereoNoiseConfig {
  PixelNoiseConfig left, right;
  double inlier_confidence = .95;
};
// Immutable session calibration in working-image pixel units. Patch weight is
// square-root information and is intentionally excluded from these base values.
class ObservationNoise {
 public:
  ObservationNoise(StereoNoiseConfig config, std::string coordinate_domain);
  const StereoNoiseConfig& config() const { return config_; }
  const std::string& domain() const { return domain_; }
  const std::string& version() const { return version_; }
  const Eigen::Matrix2d& BaseCovariance(bool right) const {
    return covariance_[right];
  }
  const Eigen::Matrix2d& Whitening(bool right) const {
    return whitening_[right];
  }
  double ChiSquareThreshold(int dof) const;

 private:
  StereoNoiseConfig config_;
  std::string domain_, version_;
  std::array<Eigen::Matrix2d, 2> covariance_, whitening_;
  std::array<double, 3> thresholds_;
};
std::shared_ptr<const ObservationNoise> DefaultObservationNoise(bool raw);
}  // namespace keyframe
#endif
