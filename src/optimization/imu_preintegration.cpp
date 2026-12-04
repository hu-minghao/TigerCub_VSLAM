#include <Eigen/Cholesky>
#include <cmath>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/imu.h"

namespace keyframe {
namespace {
Matrix3 Skew(const Vector3& v) {
  Matrix3 result;
  result << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return result;
}
Eigen::Quaterniond Exp(const Vector3& v) {
  const double angle = v.norm();
  return angle < 1e-12
             ? Eigen::Quaterniond(1, v.x() * .5, v.y() * .5, v.z() * .5)
                   .normalized()
             : Eigen::Quaterniond(Eigen::AngleAxisd(angle, v / angle));
}
Matrix3 RightJacobian(const Vector3& v) {
  const double theta = v.norm();
  const Matrix3 skew = Skew(v);
  if (theta < 1e-5) return Matrix3::Identity() - .5 * skew + skew * skew / 6;
  return Matrix3::Identity() - (1 - std::cos(theta)) / (theta * theta) * skew +
         (theta - std::sin(theta)) / (theta * theta * theta) * skew * skew;
}
Preintegration Integrate(const std::vector<ImuSample>& samples,
                         const ImuNoise& noise,
                         const Eigen::Matrix<double, 6, 1>& bias,
                         bool covariance) {
  if (samples.size() < 2)
    throw std::runtime_error("Insufficient preintegration samples");
  Preintegration result;
  result.bias = bias;
  Eigen::Matrix<double, 9, 9> p = Eigen::Matrix<double, 9, 9>::Zero();
  for (size_t i = 1; i < samples.size(); ++i) {
    const double dt = (samples[i].timestamp - samples[i - 1].timestamp) * 1e-9;
    if (dt <= 0 || dt > .02)
      throw std::runtime_error("IMU gap or unordered preintegration samples");
    const Vector3 gyro =
        .5 * (samples[i - 1].gyro + samples[i].gyro) - bias.head<3>();
    const Vector3 acceleration =
        .5 * (samples[i - 1].acceleration + samples[i].acceleration) -
        bias.tail<3>();
    const Matrix3 r =
        (result.rotation * Exp(gyro * (.5 * dt))).toRotationMatrix();
    if (covariance) {
      Eigen::Matrix<double, 9, 9> f = Eigen::Matrix<double, 9, 9>::Identity();
      f.block<3, 3>(0, 0) = Exp(-gyro * dt).toRotationMatrix();
      const Matrix3 midpoint_transport =
          Exp(-gyro * (.5 * dt)).toRotationMatrix();
      const Matrix3 midpoint_jacobian = RightJacobian(gyro * (.5 * dt));
      f.block<3, 3>(3, 0) = -r * Skew(acceleration) * midpoint_transport * dt;
      f.block<3, 3>(6, 0) =
          -.5 * r * Skew(acceleration) * midpoint_transport * dt * dt;
      f.block<3, 3>(6, 3) = Matrix3::Identity() * dt;
      Eigen::Matrix<double, 9, 6> g = Eigen::Matrix<double, 9, 6>::Zero();
      g.block<3, 3>(0, 0) = RightJacobian(gyro * dt) * dt;
      g.block<3, 3>(3, 0) =
          -.5 * r * Skew(acceleration) * midpoint_jacobian * dt * dt;
      g.block<3, 3>(6, 0) =
          -.25 * r * Skew(acceleration) * midpoint_jacobian * dt * dt * dt;
      g.block<3, 3>(3, 3) = r * dt;
      g.block<3, 3>(6, 3) = .5 * r * dt * dt;
      Eigen::Matrix<double, 6, 1> variance;
      variance.head<3>().setConstant(noise.gyro * noise.gyro / dt);
      variance.tail<3>().setConstant(noise.acceleration * noise.acceleration /
                                     dt);
      p = (f * p * f.transpose() + g * variance.asDiagonal() * g.transpose())
              .eval();
    }
    result.position += result.velocity * dt + .5 * r * acceleration * dt * dt;
    result.velocity += r * acceleration * dt;
    result.rotation = (result.rotation * Exp(gyro * dt)).normalized();
    result.dt += dt;
  }
  if (covariance) {
    p.diagonal().array() += 1e-14;
    Eigen::LLT<Eigen::Matrix<double, 9, 9>> llt(p);
    if (llt.info() != Eigen::Success)
      throw std::runtime_error("Invalid IMU covariance");
    result.information =
        llt.matrixL().solve(Eigen::Matrix<double, 9, 9>::Identity());
  }
  return result;
}
}  // namespace
Preintegration Preintegrate(const std::vector<ImuSample>& samples,
                            const ImuNoise& noise,
                            const Eigen::Matrix<double, 6, 1>& bias) {
  auto result = Integrate(samples, noise, bias, true);
  constexpr double epsilon = 1e-5;
  for (int k = 0; k < 6; ++k) {
    auto shifted = bias;
    shifted[k] += epsilon;
    const auto perturbed = Integrate(samples, noise, shifted, false);
    const Eigen::AngleAxisd rotation(result.rotation.conjugate() *
                                     perturbed.rotation);
    result.bias_jacobian.block<3, 1>(0, k) =
        rotation.axis() * rotation.angle() / epsilon;
    result.bias_jacobian.block<3, 1>(3, k) =
        (perturbed.velocity - result.velocity) / epsilon;
    result.bias_jacobian.block<3, 1>(6, k) =
        (perturbed.position - result.position) / epsilon;
  }
  return result;
}
}  // namespace keyframe
