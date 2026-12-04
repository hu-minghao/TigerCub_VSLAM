#include <cmath>
#include <stdexcept>
#include <vector>

#include "extras/vslam_keyframe_localization/final_loop_optimization.h"
#include "extras/vslam_keyframe_localization/stereo_factor_factory.h"

namespace {
using namespace keyframe;

void Check(bool valid, const char* message) {
  if (!valid) throw std::runtime_error(message);
}

Observation Observe(const Camera& camera, const CameraPose& pose,
                    const Vector3& position, int id,
                    const StereoModelContext* raw) {
  const Vector3 local = pose.Transform(position);
  Observation result;
  result.point = id;
  if (raw) {
    Eigen::Vector2d left, right;
    Check(raw->rig().ProjectLeft(local, left) &&
              raw->rig().ProjectRight(local, right),
          "Synthetic raw point must be projectable");
    result.pixel = {float(left.x()), float(left.y())};
    result.right = float(right.x());
    result.right_y = float(right.y());
    return result;
  }
  result.pixel.x = camera.fx * local.x() / local.z() + camera.cx;
  result.pixel.y = camera.fy * local.y() / local.z() + camera.cy;
  result.right = result.pixel.x - camera.fx * camera.baseline / local.z();
  return result;
}

std::shared_ptr<const StereoObservationGeometry> MakeRawGeometry(
    const Camera& camera) {
  const CameraCalibration calibration{
      CameraProjection::kKannalaBrandt4,
      640,
      480,
      {camera.fx, camera.fy, camera.cx, camera.cy},
      {.018, -.011, .004, -.001}};
  const auto model = MakeCameraModel(calibration);
  Eigen::Matrix4d right = Eigen::Matrix4d::Identity();
  right(0, 3) = camera.baseline;
  right(1, 3) = .008;
  const auto context = std::make_shared<StereoModelContext>(
      model, model, Eigen::Matrix4d::Identity(), right);
  ImageGeometrySpec geometry;
  geometry.camera_id = geometry.source_camera_id = 0;
  geometry.domain = MeasurementDomain::kRawSensorPixel;
  geometry.source_model = geometry.working_model = model;
  geometry.calibration_version = context->fingerprint();
  geometry.working_calibration_version = context->fingerprint();
  geometry.processing_version = "test";
  const ImageGeometry left(geometry);
  geometry.camera_id = geometry.source_camera_id = 1;
  return std::make_shared<StereoObservationGeometry>(context->nominalCamera(),
                                                     context, context, left,
                                                     ImageGeometry(geometry));
}

void OptimizeMap(bool raw, bool archive = false) {
  const Camera camera{300, 300, 320, 240, .1};
  const auto geometry = raw ? MakeRawGeometry(camera) : nullptr;
  const auto session = raw ? NewObservationSession() : 0;
  const auto noise = raw ? std::make_shared<const ObservationNoise>(
                               StereoNoiseConfig{}, "raw_sensor_pixel")
                         : nullptr;
  const StereoFactorFactory factory(raw ? geometry->camera() : camera, geometry,
                                    session, noise);
  const auto* model = raw ? geometry->workingModel().get() : nullptr;
  std::vector<StereoFrame> frames(5);
  const std::vector<int> keys{0, 1, 3, 4};
  const std::vector<double> centers{0, .6, .44, .3, .05};
  std::vector<Landmark> points;
  std::vector<Vector3> truth;
  for (int j = 0; j < 30; ++j) {
    truth.emplace_back((j % 6 - 2.5) * .2, (j / 6 - 2.) * .15,
                       3. + .1 * (j % 3));
    points.push_back({truth.back() + Vector3(.02, -.01, .22)});
  }
  for (int j = 0; j < 30; ++j)
    points.push_back({truth[j] + Vector3(.045, .015, -.12)});
  for (int i = 0; i < static_cast<int>(frames.size()); ++i) {
    auto& frame = frames[i];
    frame.id = i;
    frame.timestamp = 100 + i;
    frame.keyframe = i != 2;
    frame.anchor = frame.keyframe ? i : 1;
    frame.pose.translation.x() = -centers[i];
    if (i >= 2) frame.pose.translation.x() -= .02;
    if (!frame.keyframe) continue;
    CameraPose true_pose;
    true_pose.translation.x() = -centers[i];
    for (int j = 0; j < 30; ++j)
      frame.observations.push_back(
          Observe(camera, true_pose, truth[j], i < 2 ? j : j + 30, model));
    if (raw) ObservationPublisher(session, geometry, noise).Stamp(frame);
  }
  LoopGeometryResult loop;
  loop.accepted = true;
  loop.reference = 0;
  loop.current = 4;
  loop.current_from_reference.translation.x() = -.05;
  loop.constraint.information_diagonal.fill(4000);
  loop.matches = loop.inliers = 30;
  for (int j = 0; j < 30; ++j) loop.pairs.push_back({j, j, j, j + 30});

  std::vector<StereoFrame> archived_endpoints;
  std::vector<std::vector<int>> archived_points;
  if (archive) {
    archived_endpoints.push_back(frames[0]);
    archived_points.resize(frames.size());
    for (const auto& observation : frames[0].observations)
      archived_points[0].push_back(observation.point);
    frames[0].observations.clear();
  }
  const LocalMapReadView map{frames, points, keys};
  const auto empty = OptimizeFinalLoops(map, factory, {}, {}, {});
  Check(!empty.usable && empty.frames.empty() && empty.optimized_points == 0,
        "No new loop must skip the candidate solve");

  const auto result =
      OptimizeFinalLoops(map, factory, {}, {}, {loop}, {}, 0, {},
                         archived_points, archived_endpoints);
  Check(result.usable, result.reason.c_str());
  if (archive)
    Check(
        result.frames[0].observations.empty() &&
            result.fusion.Representative(30) == 0 &&
            archived_endpoints.front().observations.size() == 30,
        "Archived loop evidence must not restore or rewrite the live payload");
  Check(result.optimized_points >= 15 && result.updated_points >= 15 &&
            result.cross_loop_points >= 15 &&
            result.final_pixel_rmse < result.initial_pixel_rmse,
        "Final solve must improve measured residuals with free XYZ variables");
  Check((result.points[0].position - truth[0]).norm() <
            .5 * (points[0].position - truth[0]).norm(),
        "Map point must improve beyond its fixed-gauge host propagation");
  Check(result.frames[0].pose.translation == frames[0].pose.translation &&
            result.frames[0].pose.rotation == frames[0].pose.rotation,
        "Gauge frame must stay fixed exactly");
  double joint_delta = 0;
  for (size_t i = 0; i < keys.size(); ++i)
    joint_delta = std::max(joint_delta, (result.frames[keys[i]].pose.Center() -
                                         result.graph_only_poses[i].Center())
                                            .norm());
  Check(joint_delta > 1e-9 && joint_delta <= .006,
        "Joint solve must allow bounded corrections around the pose graph");
  const auto before_anchor = Compose(frames[2].pose, Inverse(frames[1].pose));
  const auto after_anchor =
      Compose(result.frames[2].pose, Inverse(result.frames[1].pose));
  Check(before_anchor.translation.isApprox(after_anchor.translation, 1e-10),
        "Ordinary frame must preserve its anchor-relative pose");
  Check((points[0].position - truth[0]).norm() > .2 &&
            frames[4].observations[0].point == 30,
        "Candidate solve must not mutate the frozen map");

  auto invalid = loop;
  invalid.current_from_reference.translation.y() += 30;
  Check(!OptimizeFinalLoops(map, factory, {}, {}, {invalid}).usable,
        "Conflicting graph measurement must not produce a map candidate");

  const auto timed = OptimizeFinalLoops(map, factory, {}, {}, {loop}, {}, 1e-9);
  Check(!timed.usable && timed.frames.empty(),
        "Exhausted budget must not produce a partial candidate");
}
}  // namespace

int main() {
  OptimizeMap(false);
  OptimizeMap(true);
  OptimizeMap(true, true);
}
