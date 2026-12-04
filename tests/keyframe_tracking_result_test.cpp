#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/bundle_solver_internal.h"
#include "extras/vslam_keyframe_localization/tracking_result.h"

using namespace keyframe;
namespace {
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
void Near(const std::optional<double>& value, double expected,
          const char* message) {
  Check(value && std::abs(*value - expected) < 1e-9, message);
}
template <class F>
void Reject(F f) {
  try {
    f();
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("invalid cohort binding accepted");
}
std::shared_ptr<const StereoObservationGeometry> Geometry(bool raw,
                                                          int width = 640,
                                                          int height = 480) {
  Camera camera{200, 200, 320, 240, .2};
  auto context = std::make_shared<StereoModelContext>(camera, width, height);
  auto model = MakeCameraModel(context->rig().left().calibration());
  ImageGeometrySpec left;
  left.camera_id = raw ? 0 : 2;
  left.source_camera_id = 0;
  left.domain = raw ? MeasurementDomain::kRawSensorPixel
                    : MeasurementDomain::kRectifiedPixel;
  left.source_model = model;
  left.working_model = model;
  left.calibration_version = context->fingerprint();
  left.working_calibration_version = context->fingerprint();
  left.processing_version = "tracking-quality-test";
  auto right = left;
  right.camera_id = raw ? 1 : 3;
  right.source_camera_id = 1;
  return std::make_shared<StereoObservationGeometry>(
      camera, context, context, ImageGeometry(left), ImageGeometry(right));
}
struct Fixture {
  std::shared_ptr<const StereoObservationGeometry> geometry;
  std::shared_ptr<const ObservationNoise> noise;
  SessionId session = NewObservationSession();
  StereoFactorFactory factory;
  StereoFrame frame;
  std::vector<Landmark> points;
  explicit Fixture(bool raw = false, StereoNoiseConfig config = {},
                   int width = 640, int height = 480)
      : geometry(Geometry(raw, width, height)),
        noise(std::make_shared<ObservationNoise>(
            config, raw ? "raw_sensor_pixel" : "rectified_pixel")),
        factory(geometry->camera(), geometry, session, noise) {
    frame.id = 7;
    frame.timestamp = 123456;
  }
  void Stamp() { ObservationPublisher(session, geometry, noise).Stamp(frame); }
  void Populate(int count, bool stereo = true) {
    for (int i = 0; i < count; ++i) {
      const float u = 80 + (i % 4) * 160, v = 60 + ((i / 4) % 4) * 120;
      points.push_back({Vector3((u - 320) / 40., (v - 240) / 40., 5)});
      frame.observations.push_back(
          {i, {u, v}, stereo ? u - 8 : -1, stereo ? v : -1, 1});
    }
    Stamp();
  }
  TrackingResult Describe(const std::vector<ObservationGroupId>& cohort,
                          bool success = true, bool initializing = false) {
    return DescribeTracking(frame, cohort, points, factory, success,
                            initializing);
  }
};

void CohortAndRetention() {
  Fixture f;
  f.Populate(20);
  const auto cohort = CaptureTrackingCohort(f.frame);
  Check(cohort.size() == 20 && std::is_sorted(cohort.begin(), cohort.end()),
        "cohort must have sorted unique group identities");
  f.frame.observations.push_back(f.frame.observations.front());
  Check(CaptureTrackingCohort(f.frame) == cohort,
        "same group duplicates must not inflate cohort");
  f.frame.observations.pop_back();
  for (auto& o : f.frame.observations) o.point = 0;
  Check(CaptureTrackingCohort(f.frame) == cohort,
        "landmark aliases must preserve distinct groups");
  f.frame.observations.erase(f.frame.observations.begin(),
                             f.frame.observations.begin() + 10);
  f.frame.observations.push_back({0, {320, 240}, 312, 240, 1});
  f.Stamp();
  auto with_duplicates = cohort;
  with_duplicates.push_back(cohort.front());
  auto result = f.Describe(with_duplicates);
  Check(
      result.quality.input_observations == 20 &&
          result.quality.retained_input_observations == 10 &&
          result.quality.final_observations == 11,
      "retention must use cohort intersection, excluding local-map additions");
  Near(result.quality.inlier_ratio, .5, "retention ratio must stay bounded");
  Check(CaptureTrackingCohort(StereoFrame{}).empty(), "empty cohort");
  f.frame.observations[0].binding.reset();
  Reject([&] { CaptureTrackingCohort(f.frame); });
  f.frame.observations.erase(f.frame.observations.begin());
  auto binding = *f.frame.observations[0].binding;
  binding.group = 0;
  f.frame.observations[0].binding =
      std::make_shared<const ObservationBinding>(binding);
  Reject([&] { CaptureTrackingCohort(f.frame); });
  for (int invalid = 0; invalid < 7; ++invalid) {
    auto frame = f.frame;
    auto bad = *frame.observations[0].binding;
    bad.group = cohort.back();
    if (invalid == 0) bad.session = 0;
    if (invalid == 1) bad.track = 0;
    if (invalid == 2) bad.measurements[0] = 0;
    if (invalid == 3) bad.measurements[1] = 0;
    if (invalid == 4) ++bad.frame;
    if (invalid == 5) ++bad.timestamp;
    if (invalid == 6) bad.geometry.reset();
    frame.observations[0].binding =
        std::make_shared<const ObservationBinding>(bad);
    Reject([&] { CaptureTrackingCohort(frame); });
  }
}

// Closed-form inverse of the 2x2 covariance; does not reuse costs/whitening.
double Quadratic(double u, double v, const PixelNoiseConfig& noise) {
  const double x = u / noise.sigma_u, y = v / noise.sigma_v;
  return (x * x - 2 * noise.correlation * x * y + y * y) /
         (1 - noise.correlation * noise.correlation);
}
void AnalyticResiduals(bool raw, bool stereo) {
  StereoNoiseConfig config;
  config.left = {2, 3, .5};
  config.right = {4, 5, -.25};
  Fixture f(raw, config);
  f.frame.pose.rotation =
      Eigen::AngleAxisd(std::acos(-1.) / 2, Vector3::UnitZ())
          .toRotationMatrix();
  f.frame.pose.translation = Vector3(.5, -.5, 1);
  f.points.push_back({Vector3(2, -1, 4)});
  // World (2,-1,4) -> camera (1.5,1.5,5), pixels (380,300)/(372,300).
  f.frame.observations = {
      {0, {377, 302}, stereo ? 368.f : -1.f, stereo ? 298.f : -1.f, .5f}};
  f.Stamp();
  const auto result = f.Describe(CaptureTrackingCohort(f.frame));
  double squared = .25 * Quadratic(3, -2, config.left);
  if (stereo) squared += .25 * (raw ? Quadratic(4, 2, config.right) : 1.);
  const int dof = stereo ? (raw ? 4 : 3) : 2;
  Near(result.quality.normalized_rmse, std::sqrt(squared / dof),
       "analytic normalized RMS: whitening, pose, patch weight and effective "
       "DOF");
  Near(result.quality.mahalanobis_p95, std::sqrt(squared),
       "analytic group Mahalanobis norm");
  Check(result.quality.stereo_observations == (stereo ? 1 : 0),
        "stereo requires actual measured right components");
}
void ResidualsMatchSolverCost(bool raw, bool stereo) {
  StereoNoiseConfig config;
  config.left = {2, 3, .5};
  config.right = {4, 5, -.25};
  Fixture f(raw, config);
  f.frame.pose.rotation =
      Eigen::AngleAxisd(.4, Vector3(1, 2, 3).normalized()).toRotationMatrix();
  // A rotation within the accepted tolerance still passes through the
  // solver's angle-axis representation when evaluating residuals.
  f.frame.pose.rotation.col(0) *= 1. + 4e-7;
  f.frame.pose.translation = Vector3(.5, -.5, 1);
  f.points.push_back({Vector3(2, -1, 4)});
  f.frame.observations = {
      {0, {377, 302}, stereo ? 368.f : -1.f, stereo ? 298.f : -1.f, .5f}};
  f.Stamp();

  const auto cost = f.factory.MakeCost(f.frame.observations.front());
  const Variables variables(f.frame.pose);
  const double* parameters[] = {variables.data.data(),
                                f.points.front().position.data()};
  double residuals[4];
  Check(cost->Evaluate(parameters, residuals, nullptr), "solver projection");
  double squared = 0;
  for (int i = 0; i < cost->num_residuals(); ++i)
    squared += residuals[i] * residuals[i];

  const auto result = f.Describe(CaptureTrackingCohort(f.frame));
  const int dof = stereo ? (raw ? 4 : 3) : 2;
  Near(result.quality.normalized_rmse, std::sqrt(squared / dof),
       "tracking RMS must match solver residuals for an accepted pose");
  Near(result.quality.mahalanobis_p95, std::sqrt(squared),
       "tracking Mahalanobis norm must match solver residuals");
}
void MixedResidualsAndP95() {
  for (bool raw : {false, true}) {
    Fixture f(raw);
    f.points = {{Vector3(0, 0, 5)}, {Vector3(0, 0, 5)}};
    f.frame.observations = {{0, {317, 236}, -1, -1, 1},
                            {1, {320, 240}, 310, 237, 1}};
    f.Stamp();
    auto result = f.Describe(CaptureTrackingCohort(f.frame));
    Near(result.quality.normalized_rmse, std::sqrt(raw ? 38. / 6 : 29. / 5),
         "mixed effective DOF sum");
    Near(result.quality.mahalanobis_p95, 5, "mixed group norms");
  }
  Fixture f;
  f.points = {{Vector3(0, 0, 5)}};
  for (int i = 1; i <= 20; ++i)
    f.frame.observations.push_back({0, {320.f - i, 240}, -1, -1, 1});
  f.Stamp();
  auto result = f.Describe(CaptureTrackingCohort(f.frame));
  Near(result.quality.normalized_rmse, std::sqrt(71.75),
       "pooled RMS must use squared residuals and DOF");
  Near(result.quality.mahalanobis_p95, 19, "P95 must use nearest rank");
}
void SpatialEvidence() {
  Fixture f(false, {}, 320, 240);
  f.points = {{Vector3(0, 0, 5)}};
  const float nan = std::numeric_limits<float>::quiet_NaN();
  f.frame.observations = {{0, {0, 0}},     {0, {79.99f, 59.99f}},
                          {0, {80, 60}},   {0, {319.99f, 239.99f}},
                          {0, {320, 200}}, {0, {200, 240}},
                          {0, {-1, 10}},   {0, {10, -1}},
                          {0, {nan, 10}}};
  f.Stamp();
  auto result = f.Describe({});
  Check(
      result.quality.occupied_cells == 3 &&
          result.quality.image_coverage == 3. / 16,
      "grid must use working bounds and half-open cells, ignoring bad pixels");
  Check(!result.quality.inlier_ratio && !result.quality.normalized_rmse &&
            !result.quality.mahalanobis_p95 && !result.reason.empty(),
        "invalid residual must omit all residual evidence with a reason");
}
void MissingEvidence() {
  Fixture f;
  auto empty = f.Describe({});
  Check(!empty.quality.normalized_rmse && !empty.quality.mahalanobis_p95 &&
            !empty.quality.inlier_ratio,
        "empty evidence must not fabricate zero statistics");
  f.Populate(16);
  const auto cohort = CaptureTrackingCohort(f.frame);
  for (int invalid = 0; invalid < 5; ++invalid) {
    auto frame = f.frame;
    auto points = f.points;
    if (invalid == 0) frame.observations.back().point = 1000;
    if (invalid == 1) frame.observations.back().point = -1;
    if (invalid == 2) points.back().position.z() = -5;
    if (invalid == 3)
      points.back().position.x() = std::numeric_limits<double>::infinity();
    if (invalid == 4) frame.observations.back().binding.reset();
    const auto result =
        DescribeTracking(frame, cohort, points, f.factory, true);
    Check(
        !result.quality.normalized_rmse && !result.quality.mahalanobis_p95 &&
            result.quality.final_observations == 16 && !result.reason.empty(),
        "invalid final observation must suppress partial residual statistics");
    Check(result.state == TrackingState::kDegraded && result.pose_valid,
          "missing residual evidence is advisory degradation");
  }
  StereoFactorFactory unbound(f.geometry->camera());
  auto result = DescribeTracking(f.frame, cohort, f.points, unbound, true);
  Check(result.quality.occupied_cells == 0 &&
            result.calibration_version.empty() &&
            result.noise_version.empty() && !result.quality.normalized_rmse &&
            !result.reason.empty() && result.state == TrackingState::kDegraded,
        "unbound geometry must not fabricate identity/spatial/normalized "
        "evidence");
}
void InvalidMeasurementPreservesCounts() {
  Fixture f;
  f.Populate(16);
  const auto cohort = CaptureTrackingCohort(f.frame);
  f.frame.observations.back().pixel.x = std::numeric_limits<float>::quiet_NaN();
  const auto result = f.Describe(cohort);
  Check(
      result.quality.input_observations == 16 &&
          result.quality.retained_input_observations == 16 &&
          result.quality.final_observations == 16 &&
          result.quality.stereo_observations == 16 &&
          !result.quality.normalized_rmse && !result.quality.mahalanobis_p95,
      "bad residual values must preserve valid identities and right evidence");
  Near(result.quality.inlier_ratio, 1,
       "identity retention independent of pixels");
}
void StereoSupport() {
  Fixture mono;
  mono.Populate(30, false);
  Check(
      !mono.Describe(CaptureTrackingCohort(mono.frame), true, true).pose_valid,
      "initialization requires thirty stereo observations, not mono support");
  Fixture raw(true);
  raw.Populate(30);
  const auto cohort = CaptureTrackingCohort(raw.frame);
  raw.frame.observations.back().right_y = -1;
  const auto result = raw.Describe(cohort, true, true);
  Check(!result.pose_valid && result.quality.stereo_observations == 29 &&
            !result.quality.normalized_rmse,
        "raw stereo support requires measured right v");
  Fixture rectified;
  rectified.Populate(30);
  for (auto& o : rectified.frame.observations) o.right_y = -1;
  Check(rectified.Describe(CaptureTrackingCohort(rectified.frame), true, true)
            .pose_valid,
        "rectified stereo needs right u only");
}
void InitializationValidMeasurementSupport() {
  for (bool raw : {false, true}) {
    for (int count : {30, 31}) {
      for (int invalid = 0; invalid < 3; ++invalid) {
        Fixture f(raw);
        f.Populate(count);
        const auto cohort = CaptureTrackingCohort(f.frame);
        auto& observation = f.frame.observations.back();
        if (invalid == 0)
          observation.pixel.x = std::numeric_limits<float>::quiet_NaN();
        if (invalid == 1) observation.weight = 0;
        if (invalid == 2) {
          auto binding = *observation.binding;
          binding.session = NewObservationSession();
          observation.binding =
              std::make_shared<const ObservationBinding>(binding);
        }
        const auto result = f.Describe(cohort, true, true);
        Check(
            result.pose_valid == (count == 31) &&
                result.state == (count == 31 ? TrackingState::kInitializing
                                             : TrackingState::kLost),
            "initialization support requires thirty fully valid measurements");
        Check(result.quality.stereo_observations == count &&
                  result.quality.retained_input_observations == count &&
                  !result.quality.normalized_rmse &&
                  !result.quality.mahalanobis_p95,
              "invalid initialization measurements preserve public evidence "
              "counts");
      }
    }
  }
}
void RigidPose() {
  Fixture f;
  f.Populate(16);
  const auto cohort = CaptureTrackingCohort(f.frame);
  for (int invalid = 0; invalid < 3; ++invalid) {
    f.frame.pose.rotation = Matrix3::Identity();
    if (invalid == 0) f.frame.pose.rotation(0, 0) = 2;
    if (invalid == 1) f.frame.pose.rotation(0, 0) = -1;
    if (invalid == 2) f.frame.pose.rotation(0, 1) = .01;
    const auto result = f.Describe(cohort);
    Check(!result.pose_valid && result.state == TrackingState::kLost &&
              !result.quality.normalized_rmse && !result.reason.empty(),
          "finite non-SO(3) rotation must be Lost, not reinterpreted by costs");
  }
}
void StatesAndCopies() {
  for (int count : {14, 15, 29, 30}) {
    Fixture f;
    f.Populate(count);
    const auto cohort = CaptureTrackingCohort(f.frame);
    const auto ordinary = f.Describe(cohort);
    const auto initial = f.Describe(cohort, true, true);
    Check(ordinary.pose_valid == (count >= 15) &&
              ordinary.state == (count >= 15 ? TrackingState::kTracking
                                             : TrackingState::kLost),
          "ordinary baseline support is fifteen");
    Check(initial.pose_valid == (count >= 30) &&
              initial.state == (count >= 30 ? TrackingState::kInitializing
                                            : TrackingState::kLost),
          "initialization baseline support is thirty");
  }
  Fixture f;
  f.Populate(30);
  auto cohort = CaptureTrackingCohort(f.frame);
  f.frame.observations.resize(15);
  auto result = f.Describe(cohort);
  Check(result.state == TrackingState::kTracking, "ratio .5 is not degraded");
  cohort.push_back(99999999);
  Check(f.Describe(cohort).state == TrackingState::kDegraded,
        "ratio below .5 must degrade");
  Check(f.Describe({}).state == TrackingState::kDegraded,
        "missing ratio must degrade");
  cohort = CaptureTrackingCohort(f.frame);
  for (size_t i = 0; i < f.frame.observations.size(); ++i)
    f.frame.observations[i].pixel = {80.f + (i % 4) * 160.f, 60};
  Check(f.Describe(cohort).state == TrackingState::kTracking,
        "exactly four occupied cells is sufficient");
  for (auto& o : f.frame.observations) o.pixel = {320, 240};
  Check(f.Describe(cohort).state == TrackingState::kDegraded,
        "fewer than four occupied cells must degrade");
  f.frame.status = "relocalized";
  result = f.Describe(cohort);
  Check(
      result.relocalized && result.frame.status == "relocalized" &&
          !result.map_version &&
          result.calibration_version ==
              f.geometry->workingModel()->fingerprint() &&
          result.noise_version == f.noise->version(),
      "result must carry bound identities/status and no invented map version");
  auto copied = result;
  copied.frame.observations[0].pixel.x = -123;
  copied.frame.pose.translation.x() = 99;
  Check(result.frame.observations[0].pixel.x == 320 &&
            f.frame.pose.translation.x() == 0 &&
            result.frame.observations[0].binding ==
                f.frame.observations[0].binding,
        "frame values must be copied and only immutable bindings shared");
  auto failed = DescribeTracking(f.frame, cohort, f.points, f.factory, false,
                                 false, "pose estimation failed");
  Check(!failed.pose_valid && failed.state == TrackingState::kLost &&
            failed.reason.find("pose estimation failed") != std::string::npos,
        "failure reason and lost state must survive adequate support");
  f.frame.pose.translation.x() = std::numeric_limits<double>::quiet_NaN();
  Check(!f.Describe(cohort).pose_valid &&
            f.Describe(cohort).state == TrackingState::kLost,
        "nonfinite translation cannot produce a valid pose");
  f.frame.pose.translation.setZero();
  f.frame.pose.rotation(0, 0) = std::numeric_limits<double>::infinity();
  Check(!f.Describe(cohort).pose_valid, "nonfinite rotation cannot be valid");
}
}  // namespace
int main() {
  int failures = 0;
  auto run = [&](const char* name, auto test) {
    try {
      test();
    } catch (const std::exception& error) {
      ++failures;
      std::cerr << name << ": " << error.what() << "\n";
    }
  };
  run("cohort and retention", CohortAndRetention);
  for (bool raw : {false, true}) {
    for (bool stereo : {false, true}) {
      run("analytic residuals", [&] { AnalyticResiduals(raw, stereo); });
      run("residuals match solver cost",
          [&] { ResidualsMatchSolverCost(raw, stereo); });
    }
  }
  run("mixed residuals and P95", MixedResidualsAndP95);
  run("spatial evidence", SpatialEvidence);
  run("missing evidence", MissingEvidence);
  run("invalid measurement counts", InvalidMeasurementPreservesCounts);
  run("stereo support", StereoSupport);
  run("validated initialization support",
      InitializationValidMeasurementSupport);
  run("rigid pose", RigidPose);
  run("states and copies", StatesAndCopies);
  if (!failures) std::cout << "tracking result quality contract passed\n";
  return failures ? 1 : 0;
}
