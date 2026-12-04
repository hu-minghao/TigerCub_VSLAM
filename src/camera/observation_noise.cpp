#include "extras/vslam_keyframe_localization/observation_noise.h"

#include <Eigen/Cholesky>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/sha256.h"

namespace keyframe {
namespace {
long double ChiSquareCdf(long double x, int dof) {
  const long double z = x / 2;
  if (z < 1) {
    // The positive incomplete-gamma series avoids cancellation near zero.
    const long double a = static_cast<long double>(dof) / 2;
    long double term = 1, sum = 1;
    for (int n = 1; n < 100; ++n) {
      term *= z / (a + n);
      sum += term;
      if (term < sum * 1e-20L) break;
    }
    return std::exp(a * std::log(z) - z - std::lgamma(a + 1)) * sum;
  }
  if (dof == 2) return -std::expm1(-z);
  if (dof == 4) return -std::expm1(-z) - z * std::exp(-z);
  const long double pi = std::acos(-1.L);
  return std::erf(std::sqrt(z)) - 2 * std::sqrt(z / pi) * std::exp(-z);
}
double Quantile(double confidence, int dof) {
  long double low = 0, high = 1;
  while (ChiSquareCdf(high, dof) < confidence) high *= 2;
  while (ChiSquareCdf(high / 2, dof) > confidence) high /= 2;
  low = high / 2;
  for (int n = 0; n < 100; ++n) {
    const long double middle = (low + high) / 2;
    if (ChiSquareCdf(middle, dof) < confidence)
      low = middle;
    else
      high = middle;
  }
  return static_cast<double>((low + high) / 2);
}
void Configure(const PixelNoiseConfig& pixel, Eigen::Matrix2d& covariance,
               Eigen::Matrix2d& whitening) {
  if (!std::isfinite(pixel.sigma_u) || !std::isfinite(pixel.sigma_v) ||
      !std::isfinite(pixel.correlation) || pixel.sigma_u <= 0 ||
      pixel.sigma_v <= 0 || std::abs(pixel.correlation) >= 1)
    throw std::invalid_argument("invalid pixel noise");
  const double cross = pixel.correlation * pixel.sigma_u * pixel.sigma_v;
  covariance << pixel.sigma_u * pixel.sigma_u, cross, cross,
      pixel.sigma_v * pixel.sigma_v;
  Eigen::LLT<Eigen::Matrix2d> factor(covariance);
  if (!covariance.allFinite() || factor.info() != Eigen::Success ||
      !(factor.matrixL().toDenseMatrix().diagonal().array() > 0).all())
    throw std::invalid_argument(
        "pixel covariance is not finite positive definite");
  whitening = factor.matrixL().solve(Eigen::Matrix2d::Identity());
  const Eigen::Matrix2d information = whitening.transpose() * whitening;
  Eigen::LLT<Eigen::Matrix2d> information_factor(information);
  if (!whitening.allFinite() || !information.allFinite() ||
      information_factor.info() != Eigen::Success ||
      !(information_factor.matrixL().toDenseMatrix().diagonal().array() > 0)
           .all())
    throw std::invalid_argument("pixel whitening is not finite invertible");
}
}  // namespace
ObservationNoise::ObservationNoise(StereoNoiseConfig config,
                                   std::string coordinate_domain)
    : config_(config), domain_(std::move(coordinate_domain)) {
  if (domain_ != "raw_sensor_pixel" && domain_ != "rectified_pixel")
    throw std::invalid_argument("invalid noise coordinate domain");
  if (!std::isfinite(config_.inlier_confidence) ||
      config_.inlier_confidence <= 0 || config_.inlier_confidence >= 1)
    throw std::invalid_argument("invalid inlier confidence");
  Configure(config_.left, covariance_[0], whitening_[0]);
  Configure(config_.right, covariance_[1], whitening_[1]);
  for (int dof = 2; dof <= 4; ++dof)
    thresholds_[dof - 2] = Quantile(config_.inlier_confidence, dof);
  std::ostringstream record;
  record.imbue(std::locale::classic());
  record << std::setprecision(17) << "observation-noise-v1 " << domain_
         << " patch-sqrt-information-v1 ";
  for (const auto& pixel : {config_.left, config_.right})
    record << pixel.sigma_u << ' ' << pixel.sigma_v << ' '
           << (pixel.correlation == 0 ? 0 : pixel.correlation) << ' ';
  record << config_.inlier_confidence;
  version_ = Sha256Bytes(record.str());
}
double ObservationNoise::ChiSquareThreshold(int dof) const {
  if (dof < 2 || dof > 4)
    throw std::invalid_argument("unsupported observation degrees of freedom");
  return thresholds_[dof - 2];
}
std::shared_ptr<const ObservationNoise> DefaultObservationNoise(bool raw) {
  static const auto raw_noise = std::make_shared<const ObservationNoise>(
      StereoNoiseConfig{}, "raw_sensor_pixel");
  static const auto rectified_noise = std::make_shared<const ObservationNoise>(
      StereoNoiseConfig{}, "rectified_pixel");
  return raw ? raw_noise : rectified_noise;
}
}  // namespace keyframe
