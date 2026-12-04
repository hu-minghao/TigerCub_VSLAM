#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/observation_contract.h"
#include "extras/vslam_keyframe_localization/observation_noise.h"
#include "keyframe_test_locale.h"

namespace {
using namespace keyframe;
void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
template <class F>
void Reject(F action) {
  try {
    action();
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("invalid noise/observation accepted");
}
std::shared_ptr<const StereoObservationGeometry> Geometry(bool raw,
                                                          int source_mode = 0) {
  Camera camera{200, 200, 320, 240, .2};
  auto context = std::make_shared<StereoModelContext>(camera, 640, 480);
  auto source_camera = camera;
  if (source_mode == 2) source_camera.fx = source_camera.fy = 400;
  if (source_mode == 3) source_camera.fx = source_camera.fy = 2;
  auto physical = source_mode ? std::make_shared<StereoModelContext>(
                                    source_camera, source_mode == 1 ? 16 : 640,
                                    source_mode == 1 ? 16 : 480)
                              : context;
  ImageGeometrySpec left;
  left.camera_id = raw ? 0 : 2;
  left.source_camera_id = 0;
  left.domain = raw ? MeasurementDomain::kRawSensorPixel
                    : MeasurementDomain::kRectifiedPixel;
  left.source_model = MakeCameraModel(physical->rig().left().calibration());
  left.working_model = MakeCameraModel(context->rig().left().calibration());
  left.calibration_version = physical->fingerprint();
  left.working_calibration_version = context->fingerprint();
  left.processing_version = "test";
  auto right = left;
  right.camera_id = raw ? 1 : 3;
  right.source_camera_id = 1;
  return std::make_shared<StereoObservationGeometry>(
      camera, physical, context, ImageGeometry(left), ImageGeometry(right));
}
void NoiseValidationAndQuantiles() {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (int side = 0; side < 2; ++side) {
    for (double invalid : {0., -1., nan, inf, 1e200, 1e-200}) {
      for (bool horizontal : {false, true}) {
        StereoNoiseConfig config;
        auto& pixel = side ? config.right : config.left;
        (horizontal ? pixel.sigma_u : pixel.sigma_v) = invalid;
        Reject([&] { ObservationNoise noise(config, "raw_sensor_pixel"); });
      }
    }
    for (double invalid : {-1., 1., nan, inf}) {
      StereoNoiseConfig config;
      (side ? config.right : config.left).correlation = invalid;
      Reject([&] { ObservationNoise noise(config, "raw_sensor_pixel"); });
    }
  }
  for (double invalid : {0., 1., -1., nan, inf}) {
    StereoNoiseConfig config;
    config.inlier_confidence = invalid;
    Reject([&] { ObservationNoise noise(config, "raw_sensor_pixel"); });
  }
  Reject([] { ObservationNoise noise({}, "pixels"); });
  StereoNoiseConfig config;
  config.left = {2, 3, .5};
  config.right = {4, 2, -.25};
  ObservationNoise noise(config, "raw_sensor_pixel");
  Eigen::Matrix2d expected;
  expected << 4, 3, 3, 9;
  Check(noise.BaseCovariance(false).isApprox(expected, 1e-14),
        "correlated covariance wrong");
  for (bool right : {false, true})
    Check((noise.Whitening(right) * noise.BaseCovariance(right) *
           noise.Whitening(right).transpose())
              .isApprox(Eigen::Matrix2d::Identity(), 1e-13),
          "whitening orientation wrong");
  const double thresholds[] = {5.9914645471, 7.8147279033, 9.4877290368};
  auto low = config;
  low.inlier_confidence = .8;
  auto high = config;
  high.inlier_confidence = .99;
  for (int dof = 2; dof <= 4; ++dof) {
    Check(std::abs(noise.ChiSquareThreshold(dof) - thresholds[dof - 2]) < 1e-9,
          "95 percent quantile wrong");
    Check(
        ObservationNoise(low, "raw_sensor_pixel").ChiSquareThreshold(dof) <
                noise.ChiSquareThreshold(dof) &&
            ObservationNoise(high, "raw_sensor_pixel").ChiSquareThreshold(dof) >
                noise.ChiSquareThreshold(dof),
        "quantile confidence not monotonic");
  }
  Reject([&] { noise.ChiSquareThreshold(1); });
  Reject([&] { noise.ChiSquareThreshold(5); });
  Check(
      noise.version() == ObservationNoise(config, "raw_sensor_pixel").version(),
      "unstable noise version");
  {
    keyframe_test::GroupedNumericLocale changed_locale;
    Check(noise.version() ==
              ObservationNoise(config, "raw_sensor_pixel").version(),
          "noise version depends on global locale");
  }
  for (int change = 0; change < 8; ++change) {
    auto changed = config;
    if (change == 0) changed.left.sigma_u += .1;
    if (change == 1) changed.left.sigma_v += .1;
    if (change == 2) changed.left.correlation += .1;
    if (change == 3) changed.right.sigma_u += .1;
    if (change == 4) changed.right.sigma_v += .1;
    if (change == 5) changed.right.correlation += .1;
    if (change == 6) changed.inlier_confidence = .9;
    Check(noise.version() !=
              ObservationNoise(
                  changed, change == 7 ? "rectified_pixel" : "raw_sensor_pixel")
                  .version(),
          "different noise shares version");
  }
  Check(DefaultObservationNoise(true) == DefaultObservationNoise(true) &&
            DefaultObservationNoise(false) == DefaultObservationNoise(false) &&
            DefaultObservationNoise(true) != DefaultObservationNoise(false),
        "default noise is not shared per domain");
}
void GeometryDerivatives() {
  for (auto projection : {CameraProjection::kPinhole, CameraProjection::kRadTan,
                          CameraProjection::kKannalaBrandt4}) {
    ImageGeometrySpec spec;
    spec.camera_id = 2;
    spec.source_camera_id = 0;
    spec.domain = MeasurementDomain::kRectifiedPixel;
    spec.working_model = MakeCameraModel(
        {CameraProjection::kPinhole, 640, 480, {400, 405, 320, 240}, {}});
    spec.source_model =
        MakeCameraModel({projection,
                         640,
                         480,
                         {400, 405, 320, 240},
                         projection == CameraProjection::kPinhole
                             ? std::vector<double>{}
                             : std::vector<double>{.02, -.005, .0005, -.0001}});
    spec.calibration_version = "source";
    spec.working_calibration_version = "working";
    spec.processing_version = "test";
    spec.source_from_working_rotation =
        Eigen::AngleAxisd(-.04, Eigen::Vector3d::UnitY()).toRotationMatrix();
    for (bool raw : {false, true}) {
      auto current = spec;
      if (raw) {
        current.camera_id = 0;
        current.domain = MeasurementDomain::kRawSensorPixel;
        current.working_model = current.source_model;
        current.working_calibration_version = current.calibration_version;
        current.source_from_working_rotation.setIdentity();
      }
      ImageGeometry geometry(current);
      const Eigen::Vector2d pixel(410, 175);
      Eigen::Vector3d bearing;
      Eigen::Vector2d source;
      Eigen::Matrix<double, 3, 2> derivative;
      Eigen::Matrix2d source_derivative;
      Check(geometry.WorkingBearingWithJacobian(pixel, bearing, derivative) &&
                geometry.ToSourcePixelWithJacobian(pixel, source,
                                                   source_derivative),
            "geometry derivative failed");
      for (int axis = 0; axis < 2; ++axis) {
        const Eigen::Vector2d step = Eigen::Vector2d::Unit(axis) * 1e-4;
        Eigen::Vector3d plus, minus;
        Eigen::Vector2d source_plus, source_minus;
        Check(current.working_model->unproject(pixel + step, plus) &&
                  current.working_model->unproject(pixel - step, minus) &&
                  geometry.ToSourcePixel(pixel + step, source_plus) &&
                  geometry.ToSourcePixel(pixel - step, source_minus),
              "finite difference fixture failed");
        Check((derivative.col(axis) - (plus - minus) / 2e-4).norm() < 1e-8 &&
                  (source_derivative.col(axis) -
                   (source_plus - source_minus) / 2e-4)
                          .norm() < 1e-7,
              "analytic derivative differs from finite difference");
      }
      Check((bearing.transpose() * derivative).norm() < 1e-12,
            "bearing derivative not tangent");
      if (raw) {
        for (Eigen::Vector2d edge :
             {Eigen::Vector2d(0, 0), Eigen::Vector2d(639, 479)})
          Check(geometry.ToSourcePixelWithJacobian(edge, source,
                                                   source_derivative) &&
                    source == edge &&
                    source_derivative == Eigen::Matrix2d::Identity(),
                "raw boundary Jacobian not exact identity");
      }
      Check(
          !geometry.WorkingBearingWithJacobian({-1, 0}, bearing, derivative) &&
              !geometry.ToSourcePixelWithJacobian({640, 0}, source,
                                                  source_derivative),
          "out of bounds derivative accepted");
    }
  }
}
void FreshDescriptors() {
  for (bool raw : {false, true}) {
    auto geometry = Geometry(raw);
    StereoNoiseConfig config;
    config.left = {2, 3, .5};
    config.right = {4, 2, -.25};
    auto noise = std::make_shared<const ObservationNoise>(
        config, raw ? "raw_sensor_pixel" : "rectified_pixel");
    auto session = NewObservationSession();
    ObservationPublisher publisher(session, geometry, noise);
    StereoFrame frame;
    frame.id = 1;
    frame.observations = {{0, {320, 240}, 310, 240}};
    frame.observations[0].weight = 2;
    publisher.Stamp(frame);
    auto binding = frame.observations[0].binding;
    auto first = DescribeObservation(frame.observations[0]);
    const auto& left = first.measurements[0];
    Eigen::Matrix2d expected;
    expected << 1, .75, .75, 2.25;
    Check(left.covariance && left.covariance->isApprox(expected) &&
              left.u_variance == 1 && left.source && left.bearing &&
              left.source->covariance.isApprox(expected) &&
              left.source->calibration_version ==
                  geometry->left().calibrationVersion(),
          "effective covariance/derived coordinate metadata wrong");
    Check(left.source->provenance ==
              (raw ? SourcePixelProvenance::kRawIdentity
                   : SourcePixelProvenance::kDerivedFromWorking),
          "source provenance wrong");
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(
        left.bearing->covariance);
    Check(std::abs(eigen.eigenvalues()[0]) < 1e-15 &&
              eigen.eigenvalues()[1] > 0 && eigen.eigenvalues()[2] > 0,
          "bearing covariance must have rank two");
    Check(first.noise_version == noise->version() &&
              first.effective_dof == (raw ? 4 : 3) &&
              first.measurements[1].factor_components == (raw ? 3 : 1),
          "factor dimension/mask wrong");
    frame.observations[0].pixel.x += 8;
    frame.observations[0].weight = 1;
    auto fresh = DescribeObservation(frame.observations[0]);
    Check(
        frame.observations[0].binding == binding &&
            fresh.measurements[0].id == left.id &&
            fresh.measurements[0].pixel.x() == 328 &&
            fresh.measurements[0].source->pixel.x() == 328 &&
            fresh.measurements[0].covariance->isApprox(4 * expected) &&
            (fresh.measurements[0].bearing->direction - left.bearing->direction)
                    .norm() > .01,
        "pixel/weight mutation reused stale descriptors or identity");
    if (!raw) {
      frame.observations[0].right_y = -1;
      auto partial = DescribeObservation(frame.observations[0]);
      const auto& right = partial.measurements[1];
      Check(
          right.valid_components == 1 && right.factor_components == 1 &&
              right.u_variance == 16 && !right.covariance && !right.source &&
              !right.bearing,
          "U-only measurement invented full covariance or derived coordinate");
    }
    frame.observations[0].right = frame.observations[0].right_y = -1;
    auto mono = DescribeObservation(frame.observations[0]);
    Check(mono.effective_dof == 2 && mono.measurements.size() == 1 &&
              mono.residual_dimension == (raw ? 2 : 3),
          "mono downgrade dimension wrong");
    auto foreign = std::make_shared<const ObservationNoise>(noise->config(),
                                                            noise->domain());
    ObservationPublisher other(session, geometry, foreign);
    StereoFrame batch;
    batch.observations = {{0, {321, 241}, -1}, frame.observations[0]};
    Reject([&] { other.Stamp(batch); });
    Check(!batch.observations[0].binding &&
              batch.observations[1].binding == binding,
          "foreign noise rejection was not atomic");
    Reject([&] {
      ObservationPublisher bad(session, geometry,
                               DefaultObservationNoise(!raw));
    });
    ObservationPublisher defaults(session, geometry);
    StereoFrame standard;
    standard.observations = {{0, {320, 240}, -1}};
    defaults.Stamp(standard);
    Check(
        standard.observations[0].binding->noise == DefaultObservationNoise(raw),
        "publisher did not use shared default context");
    frame.observations[0].weight = 0;
    Reject([&] { DescribeObservation(frame.observations[0]); });
  }
}
void OptionalSourceMapping() {
  for (int mode : {1, 2}) {
    auto geometry = Geometry(false, mode);
    ObservationPublisher publisher(NewObservationSession(), geometry);
    StereoFrame frame;
    frame.observations = {{0, {320, 240}, -1}};
    publisher.Stamp(frame);
    ValidateObservationMeasurement(frame.observations[0]);
    auto described = DescribeObservation(frame.observations[0]);
    const auto& left = described.measurements[0];
    Check(bool(left.bearing) && bool(left.covariance),
          "source mapping invalidated a working observation");
    if (mode == 1) {
      Check(!left.source, "failed source mapping invented a source pixel");
    } else {
      Check(
          left.source &&
              left.source->jacobian.isApprox(2 * Eigen::Matrix2d::Identity()) &&
              left.source->covariance.isApprox(4 * Eigen::Matrix2d::Identity()),
          "source covariance did not propagate mapping derivative");
    }
    auto missing = frame.observations[0];
    auto binding = *missing.binding;
    binding.noise.reset();
    missing.binding = std::make_shared<const ObservationBinding>(binding);
    Reject([&] { ValidateObservationMeasurement(missing); });
    Reject([&] { DescribeObservation(missing); });
  }
}
void UnrepresentableDerivedCovariance() {
  for (bool raw : {false, true}) {
    for (int covariance_case : {0, 1, 2}) {
      auto geometry = Geometry(raw, raw ? 0 : 3);
      StereoNoiseConfig config;
      config.left = {covariance_case == 2 ? 1e-149 : 1e-150,
                     covariance_case == 0 ? 1e-150 : 1e-149, 0};
      auto noise = std::make_shared<const ObservationNoise>(
          config, raw ? "raw_sensor_pixel" : "rectified_pixel");
      ObservationPublisher publisher(NewObservationSession(), geometry, noise);
      StereoFrame frame;
      frame.observations = {{0, {320, 240}, -1}};
      frame.observations[0].weight = 1e10;
      publisher.Stamp(frame);
      const auto described = DescribeObservation(frame.observations[0]);
      const auto& left = described.measurements[0];
      Check(left.covariance && left.covariance->allFinite() &&
                (*left.covariance)(0, 0) > 0 && (*left.covariance)(1, 1) > 0,
            "derived underflow invalidated representable working covariance");
      Check(bool(left.bearing) == (covariance_case == 2),
            "bearing optional did not preserve exactly representable rank two");
      Check(bool(left.source) == (raw || covariance_case == 2),
            "source optional did not preserve positive definite covariance");
    }
  }
}
void UnrepresentableWorkingCovariance() {
  for (bool raw : {false, true}) {
    for (bool overflow : {false, true}) {
      auto geometry = Geometry(raw);
      StereoNoiseConfig config;
      const double sigma = overflow ? 1e150 : 1e-150;
      config.left = {sigma, sigma, 0};
      auto noise = std::make_shared<const ObservationNoise>(
          config, raw ? "raw_sensor_pixel" : "rectified_pixel");
      ObservationPublisher publisher(NewObservationSession(), geometry, noise);
      StereoFrame frame;
      frame.observations = {{0, {320, 240}, -1}};
      frame.observations[0].weight =
          overflow ? std::numeric_limits<float>::min() : 1e20f;
      Check(std::isfinite(frame.observations[0].weight) &&
                frame.observations[0].weight > 0,
            "working covariance fixture weight must be representable positive");
      publisher.Stamp(frame);
      Reject([&] { ValidateObservationMeasurement(frame.observations[0]); });
      Reject([&] { DescribeObservation(frame.observations[0]); });
    }
  }
}
}  // namespace
int main() {
  NoiseValidationAndQuantiles();
  GeometryDerivatives();
  FreshDescriptors();
  OptionalSourceMapping();
  UnrepresentableDerivedCovariance();
  UnrepresentableWorkingCovariance();
}
