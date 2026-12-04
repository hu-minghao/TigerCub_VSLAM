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
#include "extras/vslam_keyframe_localization/geometry_cache.h"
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

std::vector<int> UniqueIds(const StereoFrame& frame) {
  std::vector<int> ids;
  for (const auto& observation : frame.observations)
    ids.push_back(observation.point);
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  return ids;
}

void CompareLegacyAndLookup(const Scene& scene, const std::string& label) {
  Camera camera{520, 515, 320, 240, .13};
  StereoOptimizer optimizer(camera);
  StereoFrame control = scene.frame;
  StereoFrame candidate = scene.frame;
  PoseDiagnostics control_diagnostics, candidate_diagnostics;
  ResetOpenCv();
  const bool control_result =
      optimizer.Track(control, scene.points, &control_diagnostics);
  std::vector<int> lookup_order;
  ResetOpenCv();
  const bool candidate_result = optimizer.TrackWithPointLookup(
      candidate,
      [&](int id) {
        lookup_order.push_back(id);
        return scene.requested.at(id);
      },
      &candidate_diagnostics);
  Check(control_result == candidate_result,
        label + ": bool return must match legacy Track");
  if (label == "early RANSAC false")
    Check(!control_result && control_diagnostics.ransac_inliers < 15,
          "Early-false fixture must fail before 15 RANSAC inliers");
  if (label == "normal scene")
    Check(control_result && control_diagnostics.refined_inliers >= 15,
          "Normal legacy tracker control must succeed with refined support");
  if (label == "near-threshold recovery") {
    const int recovered_id = 2 + 48 * 3;
    const auto retained =
        std::find_if(control.observations.begin(), control.observations.end(),
                     [recovered_id](const Observation& observation) {
                       return observation.point == recovered_id;
                     });
    Check(control_result &&
              control_diagnostics.refined_inliers >
                  control_diagnostics.ransac_inliers &&
              retained != control.observations.end(),
          "Near-threshold legacy support must be recovered after RANSAC and "
          "remain in ordered output");
  }
  Check(SameDiagnostics(control_diagnostics, candidate_diagnostics),
        label + ": all support diagnostics must match exactly");
  Check(SameFrame(control, candidate),
        label + ": final pose, ordered support, and every payload must match");
  Check(lookup_order == UniqueIds(scene.frame),
        label + ": lookup must visit each requested ID once in sorted order");
}

void SparseWeightedDuplicateSceneMatchesLegacyExactly() {
  CompareLegacyAndLookup(MakeScene(), "normal scene");
}

void RefinedSupportRecoversNearThresholdCorrespondence() {
  CompareLegacyAndLookup(MakeScene(false, false, true),
                         "near-threshold recovery");
}

void ShortAndRansacFalsePathsPreserveLegacyBehavior() {
  Camera camera{520, 515, 320, 240, .13};
  StereoOptimizer optimizer(camera);
  auto short_scene = MakeScene();
  short_scene.frame.observations.resize(8);
  StereoFrame expected = short_scene.frame;
  StereoFrame actual = short_scene.frame;
  PoseDiagnostics expected_diagnostics{10, 20, 30};
  PoseDiagnostics actual_diagnostics{10, 20, 30};
  ResetOpenCv();
  const bool expected_result =
      optimizer.Track(expected, {}, &expected_diagnostics);
  int calls = 0;
  ResetOpenCv();
  const bool actual_result = optimizer.TrackWithPointLookup(
      actual,
      [&](int) {
        ++calls;
        return Vector3::Zero();
      },
      &actual_diagnostics);
  Check(!expected_result && !actual_result && calls == 0 &&
            SameFrame(expected, actual) &&
            SameDiagnostics(expected_diagnostics, actual_diagnostics),
        "Fewer than 15 inputs must call no lookup and preserve legacy false "
        "state");

  CompareLegacyAndLookup(MakeScene(false, true), "early RANSAC false");
}

void LateFalseAfterRefinementCopiesTheModifiedFrameBack() {
  const auto scene = MakeScene(true, false);
  Camera camera{520, 515, 320, 240, .13};
  StereoOptimizer optimizer(camera);
  StereoFrame control = scene.frame;
  StereoFrame candidate = scene.frame;
  PoseDiagnostics control_diagnostics, candidate_diagnostics;
  ResetOpenCv();
  const bool control_result =
      optimizer.Track(control, scene.points, &control_diagnostics);
  Check(!control_result && control_diagnostics.ransac_inliers >= 15 &&
            control_diagnostics.refined_inliers < 15,
        "Late-false fixture must reach successful RANSAC then fail refinement");
  ResetOpenCv();
  const bool candidate_result = optimizer.TrackWithPointLookup(
      candidate, [&](int id) { return scene.requested.at(id); },
      &candidate_diagnostics);
  Check(!candidate_result &&
            SameDiagnostics(control_diagnostics, candidate_diagnostics) &&
            SameFrame(control, candidate),
        "Late false must copy legacy pose/support mutation back exactly");
}

void HugeIdsUseCompactStorageAndRestoreSourceIds() {
  Camera camera{520, 515, 320, 240, .13};
  StereoOptimizer optimizer(camera);
  const auto source = MakeScene();
  StereoFrame huge = source.frame;
  std::map<int, Vector3> lookup_values;
  std::vector<int> ids;
  for (auto& observation : huge.observations) {
    const int original = 1000000000 + (observation.point * 17);
    lookup_values.emplace(original, source.requested.at(observation.point));
    observation.point = original;
  }
  for (const auto& entry : lookup_values) ids.push_back(entry.first);
  StereoFrame oracle = huge;
  std::vector<Landmark> compact;
  for (int id : ids) compact.push_back({lookup_values.at(id)});
  for (auto& observation : oracle.observations) {
    const auto found =
        std::lower_bound(ids.begin(), ids.end(), observation.point);
    observation.point = static_cast<int>(found - ids.begin());
  }
  PoseDiagnostics actual_diagnostics, expected_diagnostics;
  ResetOpenCv();
  const bool expected = optimizer.Track(oracle, compact, &expected_diagnostics);
  Check(expected && expected_diagnostics.refined_inliers >= 15,
        "Huge-ID legacy oracle must successfully refine sufficient support");
  std::vector<int> calls;
  ResetOpenCv();
  const bool actual = optimizer.TrackWithPointLookup(
      huge,
      [&](int id) {
        calls.push_back(id);
        return lookup_values.at(id);
      },
      &actual_diagnostics);
  for (auto& observation : oracle.observations)
    observation.point = ids[observation.point];
  Check(expected == actual &&
            SameDiagnostics(expected_diagnostics, actual_diagnostics) &&
            SameFrame(oracle, huge) && calls == ids,
        "Huge stable IDs must use bounded compact storage and restore support "
        "IDs");
}

void CorrectedCacheValuesDriveTheActualTracker() {
  const auto scene = MakeScene();
  Camera camera{520, 515, 320, 240, .13};
  StereoOptimizer optimizer(camera);
  CameraPose source_host;
  source_host.rotation =
      Eigen::AngleAxisd(.22, Vector3(.2, .8, -.3).normalized())
          .toRotationMatrix();
  source_host.translation = Vector3(-.4, .2, .1);
  CameraPose before;
  before.rotation = Eigen::AngleAxisd(-.17, Vector3(1, -.4, .7).normalized())
                        .toRotationMatrix();
  before.translation = Vector3(.3, -.2, .5);
  CameraPose after;
  after.rotation = Eigen::AngleAxisd(.31, Vector3(-.1, .5, 1).normalized())
                       .toRotationMatrix();
  after.translation = Vector3(-.5, .6, -.2);
  const keyframe::GeometryCorrection correction(
      {44, 3}, {0, 5}, {CameraPose{}, before}, {CameraPose{}, after});

  std::vector<keyframe::GeometryPointCache> cache;
  cache.reserve(scene.requested.size());
  std::map<int, Vector3> corrected_values;
  std::vector<Landmark> legacy_points = scene.points;
  std::vector<StereoFrame> legacy_frames(6);
  legacy_frames[0].keyframe = true;
  legacy_frames[0].pose = CameraPose{};
  legacy_frames[5].keyframe = true;
  legacy_frames[5].pose = source_host;
  for (int id = 1; id < 5; ++id) {
    legacy_frames[id].anchor = 0;
    legacy_frames[id].pose = CameraPose{};
  }
  for (const auto& entry : scene.requested) {
    keyframe::GeometryPointCache record;
    record.point_id = entry.first;
    record.last_seq = 20;
    record.revision = 4;
    record.coordinates.anchor_id = 5;
    record.coordinates.cache_epoch = {44, 3};
    record.coordinates.graph_position = entry.second;
    record.coordinates.world_cache = entry.second;
    record.source_host_pose = source_host;
    cache.push_back(record);
    const auto value = keyframe::ReadLegacyGeometryPoint(
        record, correction.target_epoch(), &correction);
    corrected_values.emplace(entry.first, value.world);
    Observation host_observation;
    host_observation.point = entry.first;
    legacy_frames[5].observations.push_back(host_observation);
  }
  const CameraPose corrected_host = keyframe::Compose(
      source_host, keyframe::Compose(keyframe::Inverse(before), after));
  keyframe::ApplyStereoPoseGraphCorrection(
      {0, 5}, {CameraPose{}, corrected_host}, legacy_frames, legacy_points);
  for (const auto& entry : corrected_values)
    Check(
        (legacy_points[entry.first].position.array() == entry.second.array())
            .all(),
        "Cache point value must equal legacy corrected point before tracking");

  StereoFrame control = scene.frame;
  StereoFrame candidate = scene.frame;
  PoseDiagnostics control_diagnostics, candidate_diagnostics;
  ResetOpenCv();
  const bool control_result =
      optimizer.Track(control, legacy_points, &control_diagnostics);
  Check(control_result && control_diagnostics.refined_inliers >= 15,
        "Corrected-cache legacy oracle must successfully refine support");
  ResetOpenCv();
  const bool candidate_result = optimizer.TrackWithPointLookup(
      candidate, [&](int id) { return corrected_values.at(id); },
      &candidate_diagnostics);
  Check(control_result == candidate_result &&
            SameDiagnostics(control_diagnostics, candidate_diagnostics) &&
            SameFrame(control, candidate),
        "Corrected cache values must reproduce legacy Track exactly");
}

void StagingFailuresAreAtomicAndInvalidInputsReject() {
  Camera camera{520, 515, 320, 240, .13};
  StereoOptimizer optimizer(camera);
  auto scene = MakeScene();
  StereoFrame original = scene.frame;
  auto candidate = scene.frame;
  try {
    (void)optimizer.TrackWithPointLookup(candidate, [](int id) -> Vector3 {
      if (id == 17) throw std::runtime_error("lookup failed");
      return Vector3::Zero();
    });
    throw std::runtime_error("Callback exception should propagate");
  } catch (const std::runtime_error& error) {
    Check(std::string(error.what()) == "lookup failed",
          "Callback exception should propagate without replacement");
  }
  Check(SameFrame(original, candidate),
        "Callback failure must leave original frame untouched");
  candidate = scene.frame;
  try {
    (void)optimizer.TrackWithPointLookup(candidate, [](int) {
      return Vector3::Constant(std::numeric_limits<double>::infinity());
    });
    throw std::runtime_error("Nonfinite lookup should reject");
  } catch (const std::invalid_argument&) {
  }
  Check(SameFrame(original, candidate),
        "Nonfinite lookup must leave original frame untouched");
  candidate = scene.frame;
  candidate.observations[4].point = -1;
  original = candidate;
  try {
    (void)optimizer.TrackWithPointLookup(candidate,
                                         [](int) { return Vector3::Zero(); });
    throw std::runtime_error("Negative ID should reject");
  } catch (const std::out_of_range&) {
  }
  Check(SameFrame(original, candidate),
        "Negative ID must reject before original frame mutation");
  candidate = scene.frame;
  original = candidate;
  try {
    (void)optimizer.TrackWithPointLookup(candidate, {});
    throw std::runtime_error("Empty callback should reject");
  } catch (const std::invalid_argument&) {
  }
  Check(SameFrame(original, candidate),
        "Empty callback must reject before original frame mutation");
}

}  // namespace

int main() {
  try {
    SparseWeightedDuplicateSceneMatchesLegacyExactly();
    RefinedSupportRecoversNearThresholdCorrespondence();
    ShortAndRansacFalsePathsPreserveLegacyBehavior();
    LateFalseAfterRefinementCopiesTheModifiedFrameBack();
    HugeIdsUseCompactStorageAndRestoreSourceIds();
    CorrectedCacheValuesDriveTheActualTracker();
    StagingFailuresAreAtomicAndInvalidInputsReject();
    std::cout << "geometry tracking compatibility passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
