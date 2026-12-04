#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/geometry_pending_view.h"
#include "extras/vslam_keyframe_localization/stereo_graph_correction.h"

namespace {
using keyframe::Camera;
using keyframe::CameraPose;
using keyframe::Landmark;
using keyframe::Observation;
using keyframe::PoseDiagnostics;
using keyframe::StereoFrame;
using keyframe::StereoOptimizer;
using keyframe::Vector3;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

bool SamePose(const CameraPose& first, const CameraPose& second) {
  return (first.rotation.array() == second.rotation.array()).all() &&
         (first.translation.array() == second.translation.array()).all();
}

bool SameObservation(const Observation& first, const Observation& second) {
  return first.point == second.point && first.pixel.x == second.pixel.x &&
         first.pixel.y == second.pixel.y && first.right == second.right &&
         first.right_y == second.right_y && first.weight == second.weight;
}

bool SameFrame(const StereoFrame& first, const StereoFrame& second) {
  if (first.id != second.id || first.timestamp != second.timestamp ||
      !SamePose(first.pose, second.pose) || first.keyframe != second.keyframe ||
      first.anchor != second.anchor ||
      !SamePose(first.from_anchor, second.from_anchor) ||
      first.status != second.status ||
      first.observations.size() != second.observations.size())
    return false;
  for (size_t i = 0; i < first.observations.size(); ++i)
    if (!SameObservation(first.observations[i], second.observations[i]))
      return false;
  return true;
}

bool SameDiagnostics(const PoseDiagnostics& first,
                     const PoseDiagnostics& second) {
  return first.inputs == second.inputs &&
         first.ransac_inliers == second.ransac_inliers &&
         first.refined_inliers == second.refined_inliers;
}

CameraPose Pose() {
  CameraPose pose;
  pose.rotation = Eigen::AngleAxisd(.12, Vector3(.4, -.7, 1).normalized())
                      .toRotationMatrix();
  pose.translation = Vector3(.08, -.04, .16);
  return pose;
}

struct Scene {
  StereoFrame frame;
  std::vector<Landmark> points;
  std::map<int, Vector3> requested;
};

Scene MakeScene(bool late_false = false, bool early_false = false,
                bool near_threshold = false) {
  Scene scene;
  scene.frame.id = 77;
  scene.frame.timestamp = 123456789;
  scene.frame.pose = Pose();
  scene.frame.keyframe = false;
  scene.frame.anchor = 5;
  scene.frame.from_anchor = Pose();
  scene.frame.status = "tracking-fixture";
  scene.points.resize(512);
  const Camera camera{520, 515, 320, 240, .13};
  CameraPose truth;
  truth.rotation = Eigen::AngleAxisd(-.08, Vector3(-.2, 1, .3).normalized())
                       .toRotationMatrix();
  truth.translation = Vector3(-.12, .06, .09);
  const CameraPose world_from_camera = keyframe::Inverse(truth);
  for (int i = 0; i < 110; ++i) {
    const int id = 2 + i * 3;
    const Vector3 camera_point(.19 * std::sin(i * .37), .14 * std::cos(i * .23),
                               3.2 + .035 * i + .16 * std::sin(i * .17));
    const Vector3 world_point = world_from_camera.Transform(camera_point);
    scene.points[id].position = world_point;
    scene.requested.emplace(id, world_point);
    Observation observation;
    observation.point = id;
    observation.pixel = cv::Point2f(
        static_cast<float>(camera.fx * camera_point.x() / camera_point.z() +
                           camera.cx),
        static_cast<float>(camera.fy * camera_point.y() / camera_point.z() +
                           camera.cy));
    observation.right = static_cast<float>(
        observation.pixel.x - camera.fx * camera.baseline / camera_point.z());
    observation.right_y = observation.pixel.y + .375f;
    observation.weight = .65f + static_cast<float>(i % 5) * .1f;
    if (late_false) observation.right = observation.pixel.x + 1000.0f;
    if (early_false) {
      observation.pixel.x += static_cast<float>(i * 13 + 300);
      observation.pixel.y -= static_cast<float>(i * 7 + 200);
      observation.right = -1;
    } else if (!late_false && (i == 7 || i == 37 || i == 79)) {
      observation.pixel.x += 42.0f;
      observation.pixel.y -= 31.0f;
      observation.right += 65.0f;
    }
    if (near_threshold && i == 48) observation.pixel.x += 1.6f;
    scene.frame.observations.push_back(observation);
    if (i == 10 || i == 60) {
      Observation duplicate = observation;
      duplicate.weight *= .7f;
      duplicate.right_y += 2.0f;
      scene.frame.observations.push_back(duplicate);
    }
  }
  return scene;
}

void ResetOpenCv() {
  cv::setNumThreads(1);
  cv::setRNGSeed(0x5a17);
}

void PendingTrackerOracle(bool late_false, bool early_false) {
  const auto scene = MakeScene(late_false, early_false);
  Camera camera{520, 515, 320, 240, .13};
  StereoOptimizer optimizer(camera);
  const keyframe::MapCoordinateEpoch epoch{44, 3};
  const CameraPose l1 = Pose();
  CameraPose l2 = l1;
  l2.rotation = Eigen::AngleAxisd(.22, Vector3(.2, .8, -.3).normalized())
                    .toRotationMatrix();
  l2.translation = Vector3(-.4, .2, .1);
  CameraPose before = Pose(), after = Pose();
  after.rotation = Eigen::AngleAxisd(.31, Vector3(-.1, .5, 1).normalized())
                       .toRotationMatrix();
  after.translation = Vector3(-.5, .6, -.2);
  auto correction = std::make_shared<keyframe::GeometryCorrection>(
      epoch, std::vector<int>{0, 5},
      std::vector<CameraPose>{CameraPose{}, before},
      std::vector<CameraPose>{CameraPose{}, after});
  keyframe::GeometryArchiveBuilder builder(epoch);
  std::vector<StereoFrame> legacy_frames(6);
  for (int i = 0; i < 6; ++i) {
    legacy_frames[i].keyframe = i == 0 || i == 5;
    legacy_frames[i].anchor = i == 5 ? 5 : 0;
    legacy_frames[i].pose = i == 5 ? l2 : CameraPose{};
    keyframe::GeometryFrameCache cache;
    cache.frame_id = i;
    cache.last_seq = 2;
    cache.revision = 1;
    cache.keyframe = legacy_frames[i].keyframe;
    keyframe::GraphCoordinateBasis basis{i == 5 ? 5 : 0, epoch, CameraPose{}};
    cache.coordinates =
        keyframe::CaptureMapPose(i == 5 ? l1 : CameraPose{}, basis);
    cache.frozen_from_anchor = {epoch, CameraPose{}};
    cache.source_anchor_pose = i == 5 ? l1 : CameraPose{};
    builder.PutFrame({cache, basis});
  }
  for (const auto& entry : scene.requested) {
    keyframe::GeometryPointCache cache;
    cache.point_id = entry.first;
    cache.last_seq = 2;
    cache.revision = 1;
    keyframe::GraphCoordinateBasis basis{5, epoch, Pose()};
    cache.coordinates = keyframe::CaptureMapPoint(entry.second, basis);
    cache.source_host_pose = l1;
    builder.PutPoint({cache, basis});
    Observation o;
    o.point = entry.first;
    legacy_frames[5].observations.push_back(o);
  }
  auto root = builder.Freeze(2);
  auto overlay = std::make_unique<keyframe::GeometryOverlay>(epoch);
  keyframe::GeometryFrameCache latest;
  latest.frame_id = 5;
  latest.last_seq = 3;
  latest.revision = 2;
  latest.keyframe = true;
  keyframe::GraphCoordinateBasis basis{5, epoch, Pose()};
  latest.coordinates = keyframe::CaptureMapPose(l2, basis);
  latest.frozen_from_anchor = {epoch, CameraPose{}};
  latest.source_anchor_pose = l2;
  overlay->PutFrame({latest, basis});
  keyframe::PreparedGeometrySource token(root, *overlay, 3);
  auto frozen = token.Seal(overlay);
  keyframe::PendingGeometryReadView pending(
      keyframe::GeometryReadOperation(frozen), correction);
  auto legacy_points = scene.points;
  keyframe::ApplyStereoPoseGraphCorrection(
      {0, 5}, {CameraPose{}, correction->CorrectLiveAnchor(5, l2)},
      legacy_frames, legacy_points);
  for (const auto& entry : scene.requested)
    Check((pending.Point(entry.first).world.array() ==
           legacy_points[entry.first].position.array())
              .all(),
          "pending coefficients equal actual legacy correction");
  StereoFrame control = scene.frame, candidate = scene.frame;
  PoseDiagnostics expected, actual;
  ResetOpenCv();
  const bool e = optimizer.Track(control, legacy_points, &expected);
  ResetOpenCv();
  const bool a = optimizer.TrackWithPointLookup(
      candidate, [&](int id) { return pending.Point(id).world; }, &actual);
  Check(e == a && SameFrame(control, candidate) &&
            SameDiagnostics(expected, actual),
        "pending adapter must match actual Track including payload and "
        "diagnostics");
  if (!late_false && !early_false)
    Check(e && expected.refined_inliers >= 15, "success control");
  if (late_false)
    Check(!e && expected.ransac_inliers >= 15 && expected.refined_inliers < 15,
          "meaningful late failure control");
  if (early_false)
    Check(!e && expected.ransac_inliers < 15,
          "meaningful early failure control");
}
}  // namespace
int main() {
  try {
    PendingTrackerOracle(false, false);
    PendingTrackerOracle(true, false);
    PendingTrackerOracle(false, true);
    std::cout << "pending actual tracking passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
