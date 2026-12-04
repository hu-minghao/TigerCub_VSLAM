#include <cmath>
#include <fstream>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/euroc.h"
#include "extras/vslam_keyframe_localization/feature_parallel.h"
#include "extras/vslam_keyframe_localization/stereo_anchor.h"
#include "extras/vslam_keyframe_localization/stereo_archive.h"
#include "extras/vslam_keyframe_localization/stereo_joint.h"
#include "extras/vslam_keyframe_localization/stereo_photometric.h"
#include "extras/vslam_keyframe_localization/stereo_triangulation.h"

namespace {
using keyframe::AnchorPatchTracker;
using keyframe::Camera;
using keyframe::CameraPose;
using keyframe::Compose;
using keyframe::FeatureParallelExecutor;
using keyframe::Landmark;
using keyframe::Observation;
using keyframe::Relocalizer;
using keyframe::StereoFrame;
using keyframe::StereoFrontend;
using keyframe::StereoOptimizer;
using keyframe::Vector3;
void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
Observation Observe(int id, const Vector3& point, const CameraPose& pose,
                    const Camera& camera) {
  const auto local = pose.Transform(point);
  const double u = camera.fx * local.x() / local.z() + camera.cx;
  return {id, cv::Point2f(u, camera.fy * local.y() / local.z() + camera.cy),
          static_cast<float>(u - camera.fx * camera.baseline / local.z())};
}
void MetricScaleAndOutliers() {
  const Camera camera{400, 400, 320, 240, .11};
  const CameraPose truth{
      Eigen::AngleAxisd(.05, Vector3::UnitY()).toRotationMatrix(),
      Vector3(-.22, .01, .02)};
  std::vector<Landmark> points;
  std::vector<StereoFrame> frames(3);
  for (int i = 0; i < 100; ++i)
    points.push_back(
        {Vector3((i % 10 - 4.5) * .2, (i / 10 - 4.5) * .15, 4 + .1 * (i % 7))});
  frames[1].pose = truth;
  frames[2].pose = Compose(truth, truth);
  for (auto& frame : frames)
    for (int i = 0; i < 100; ++i)
      frame.observations.push_back(
          Observe(i, points[i].position, frame.pose, camera));
  const auto expected = points;
  for (auto& point : points) point.position *= 1.15;
  for (auto& frame : frames) frame.pose.translation *= 1.15;
  StereoOptimizer optimizer(camera);
  optimizer.Bundle(frames, points, {0, 1, 2}, 3, 50);
  Check((frames[1].pose.Center() - truth.Center()).norm() < 1e-4,
        "Stereo BA must recover metric translation without a scale prior");
  for (int i = 0; i < 100; ++i)
    Check((points[i].position - expected[i].position).norm() < 1e-3,
          "Stereo observations must recover metric depths");
  StereoFrame tracked = frames[1];
  tracked.pose = CameraPose{};
  for (int i = 0; i < 20; ++i)
    tracked.observations[i].pixel += cv::Point2f(40 + i, -30);
  Check(optimizer.Track(tracked, points),
        "Pose estimation must survive geometric outliers");
  Check(tracked.observations.size() == 80,
        "Corrupt observations must be rejected");
  Check((tracked.pose.Center() - truth.Center()).norm() < 1e-4,
        "Robust pose refinement must preserve metric accuracy");
}
void RefinedPoseRecoversGeometricSupport() {
  const Camera camera{400, 400, 320, 240, .11};
  const CameraPose truth{
      Eigen::AngleAxisd(.035, Vector3::UnitY()).toRotationMatrix(),
      Vector3(-.18, .015, .01)};
  std::vector<Landmark> points;
  StereoFrame frame;
  for (int i = 0; i < 80; ++i) {
    const double z = 4 + .1 * (i % 7);
    points.push_back({Vector3((i % 10 - 4.5) * .2, (i / 10 - 3.5) * .16, z)});
    auto observation = Observe(i, points.back().position, truth, camera);
    if (i >= 60 && i < 70) {
      const float shift = i % 2 == 0 ? 1.6f : -1.6f;
      observation.pixel.x += shift;
      observation.right += shift;
    } else if (i >= 70) {
      observation.pixel += cv::Point2f(35, -28);
      observation.right -= 42;
    }
    frame.observations.push_back(observation);
  }
  const auto original_observations = frame.observations;
  keyframe::PoseDiagnostics diagnostics;
  Check(StereoOptimizer(camera).Track(frame, points, &diagnostics),
        "A supported pose must survive geometric reclassification");
  Check(diagnostics.inputs == 80 && diagnostics.ransac_inliers >= 55 &&
            diagnostics.ransac_inliers < 70,
        "RANSAC must select the precise support and miss some near-threshold "
        "measurements");
  Check(diagnostics.refined_inliers > diagnostics.ransac_inliers &&
            diagnostics.refined_inliers == 70 &&
            frame.observations.size() == 70,
        "Refined pose must recover legal near-threshold observations while "
        "rejecting gross outliers");
  for (int i = 0; i < 70; ++i) {
    const auto& actual = frame.observations[i];
    const auto& expected = original_observations[i];
    Check(actual.point == i && actual.point == expected.point &&
              actual.pixel.x == expected.pixel.x &&
              actual.pixel.y == expected.pixel.y &&
              actual.right == expected.right &&
              actual.right_y == expected.right_y &&
              actual.weight == expected.weight,
          "Refined support must preserve input order and every observation "
          "field");
  }
  Check((frame.pose.Center() - truth.Center()).norm() < .005,
        "Recovered support must preserve metric pose accuracy");
}
void RelocalizationWithoutTemporalTracks() {
  const Camera camera{400, 400, 320, 240, .11};
  cv::Mat image(480, 640, CV_8U);
  cv::RNG random(17);
  random.fill(image, cv::RNG::UNIFORM, 0, 255);
  cv::GaussianBlur(image, image, {3, 3}, .7);
  auto orb = cv::ORB::create(2000);
  std::vector<cv::KeyPoint> keypoints;
  orb->detect(image, keypoints);
  StereoFrame reference;
  std::vector<Landmark> points;
  for (const auto& keypoint : keypoints) {
    if (keypoint.octave != 0) continue;
    const int id = static_cast<int>(points.size());
    const double z = 4 + .1 * (id % 7);
    points.push_back({Vector3((keypoint.pt.x - camera.cx) * z / camera.fx,
                              (keypoint.pt.y - camera.cy) * z / camera.fy, z)});
    reference.observations.push_back(
        Observe(id, points.back().position, reference.pose, camera));
  }
  Relocalizer relocalizer;
  relocalizer.Remember(image, reference);
  StereoOptimizer optimizer(camera);
  StereoFrame recovered;
  Check(relocalizer.Recover(image, recovered, points, optimizer),
        "Historical map must recover a frame with no temporal tracks");
  Check(
      recovered.status == "relocalized" && recovered.observations.size() >= 30,
      "Recovery must expose its status and geometric support");
  Check(recovered.pose.Center().norm() < 1e-4,
        "Relocalization must retain the original map coordinate system");
  const cv::Mat blank(image.size(), CV_8U, cv::Scalar(0));
  Check(!relocalizer.Recover(blank, recovered, points, optimizer),
        "A featureless image cannot be reported as a valid recovered pose");
}
void OrdinaryFrameJointRefinement() {
  const Camera camera{400, 400, 320, 240, .11};
  std::vector<Landmark> points;
  for (int i = 0; i < 80; ++i)
    points.push_back({Vector3((i % 10 - 4.5) * .2, (i / 10 - 3.5) * .15,
                              3 + .15 * (i % 7))});
  std::vector<StereoFrame> frames(7);
  std::vector<CameraPose> truth;
  for (int i = 0; i < 7; ++i) {
    auto& frame = frames[i];
    frame.id = i;
    frame.timestamp = 1000000000 + i * 50000000;
    frame.keyframe = i == 0 || i == 6;
    const CameraPose pose{
        Eigen::AngleAxisd(i * .007, Vector3::UnitY()).toRotationMatrix(),
        Vector3(-i * .03, i * .002, 0)};
    truth.push_back(pose);
    frame.pose = pose;
    for (int j = 0; j < 80; ++j)
      frame.observations.push_back(
          Observe(j, points[j].position, pose, camera));
    if (i) frame.pose.translation += Vector3(.02, -.01, .005);
  }
  for (auto& point : points) point.position *= 1.05;
  keyframe::JointStereoOptimizer(camera).Optimize(frames, points, 0, 30);
  for (int i = 0; i < 7; ++i)
    Check((frames[i].pose.Center() - truth[i].Center()).norm() < 1e-4,
          "All ordinary frames must be jointly refined with the metric map");
  const auto file =
      std::filesystem::temp_directory_path() / "keyframe_joint_archive.bin";
  auto local_frames = frames;
  auto local_points = points;
  local_points.push_back({Vector3(3, 1, 5)});
  for (int i = 5; i < 7; ++i)
    local_frames[i].pose.translation += Vector3(.01, -.005, 0);
  keyframe::JointStereoOptimizer(camera).Optimize(local_frames, local_points, 4,
                                                  30);
  for (int i = 0; i <= 4; ++i)
    Check(
        (local_frames[i].pose.rotation - frames[i].pose.rotation).norm() == 0 &&
            (local_frames[i].pose.translation - frames[i].pose.translation)
                    .norm() == 0,
        "Local joint BA must retain every historical boundary pose");
  Check((local_frames[6].pose.Center() - truth[6].Center()).norm() < 1e-4 &&
            (local_points.back().position - Vector3(3, 1, 5)).norm() == 0,
        "Local joint BA must refine active ordinary frames without changing "
        "unobserved points");
  keyframe::SaveStereoArchive(file, frames, points);
  const auto archive = keyframe::LoadStereoArchive(file);
  Check(archive.frames.size() == 7 && archive.points.size() == 80 &&
            archive.keyframes == std::vector<int>({0, 6}),
        "Archive must preserve all ordinary frames and keyframes");
  Check(
      (archive.frames[3].pose.Center() - frames[3].pose.Center()).norm() == 0 &&
          archive.frames[3].observations[9].right ==
              frames[3].observations[9].right,
      "Archive replay must preserve estimator inputs exactly");
  std::filesystem::remove(file);
}
void MultiviewAndPatchAlignment() {
  const Camera camera{400, 400, 160, 120, .11};
  std::vector<Landmark> points{{Vector3(0, 0, 4)}};
  std::vector<StereoFrame> frames(5);
  for (int i = 0; i < 5; ++i) {
    frames[i].pose.translation.x() = -.04 * i;
    frames[i].observations.push_back(
        Observe(0, points[0].position, frames[i].pose, camera));
  }
  points[0].position.z() = 4.3;
  keyframe::Retriangulate(camera, frames, points, 0);
  Check((points[0].position - Vector3(0, 0, 4)).norm() < 1e-4,
        "Multiple left/right views must recover depth without ground truth "
        "input");
  cv::Mat image(240, 320, CV_8U);
  cv::RNG random(321);
  random.fill(image, cv::RNG::UNIFORM, 30, 190);
  cv::GaussianBlur(image, image, {5, 5}, 1.1);
  StereoFrame host;
  host.observations.push_back(
      Observe(0, points[0].position, host.pose, camera));
  keyframe::AnchorPatchTracker tracker(camera);
  tracker.Remember(image, host);
  cv::Mat target;
  const cv::Mat transform = (cv::Mat_<double>(2, 3) << 1, 0, 2.4, 0, 1, -1.2);
  cv::warpAffine(image, target, transform, image.size(), cv::INTER_LINEAR);
  StereoFrame current = host;
  current.id = 1;
  current.pose.translation = Vector3(.024, -.012, 0);
  current.observations[0].pixel += cv::Point2f(2.65f, -1.4f);
  tracker.Refine(target, current, {host}, points);
  Check(cv::norm(current.observations[0].pixel - cv::Point2f(162.4f, 118.8f)) <
            .1,
        "Host patch alignment must correct accumulated subpixel track drift");
  Check(current.observations[0].weight >= .5 &&
            current.observations[0].weight <= 2,
        "Patch information must remain bounded");
}
void CloseRangeRefinement(const char* path) {
  std::ifstream input(path);
  Check(static_cast<bool>(input), "Close-range regression fixture is missing");
  Camera camera;
  input >> camera.fx >> camera.fy >> camera.cx >> camera.cy >> camera.baseline;
  StereoFrame frame;
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col) input >> frame.pose.rotation(row, col);
  for (int i = 0; i < 3; ++i) input >> frame.pose.translation[i];
  const auto initial = frame.pose;
  std::vector<Landmark> points;
  Landmark point;
  Observation feature;
  while (input >> point.position.x() >> point.position.y() >>
         point.position.z() >> feature.pixel.x >> feature.pixel.y >>
         feature.right) {
    feature.point = static_cast<int>(points.size());
    points.push_back(point);
    frame.observations.push_back(feature);
  }
  cv::setRNGSeed(7);
  Check(StereoOptimizer(camera).Track(frame, points),
        "A supported close-range pose must survive final map refinement");
  Check(frame.observations.size() > 200,
        "Refinement must retain geometric support instead of rejecting the "
        "entire frame");
  Check((frame.pose.Center() - initial.Center()).norm() < .01,
        "Refinement cannot jump away from a geometrically consistent seed");
}
void StereoBrightnessAndSurfaceWarp() {
  cv::Mat image(240, 320, CV_8U);
  cv::RNG random(651);
  random.fill(image, cv::RNG::UNIFORM, 30, 190);
  cv::GaussianBlur(image, image, {5, 5}, 1.1);
  const cv::Point2f left(160, 120);
  const double a = .04, b = -.03, disparity = 11.4;
  const cv::Mat warp = (cv::Mat_<double>(2, 3) << 1 + a, b,
                        -disparity - a * left.x - b * left.y, 0, 1, .2);
  cv::Mat target;
  cv::warpAffine(image, target, warp, image.size(), cv::INTER_LINEAR);
  target.convertTo(target, CV_8U, 1.12, 8);
  cv::Point2f right(149.0f, 120.0f);
  Check(
      keyframe::StereoPhotometricRefiner().Refine({image, target}, left, right),
      "Stereo patch refinement must handle brightness and slanted surfaces");
  Check(cv::norm(right - cv::Point2f(148.6f, 120.2f)) < .15,
        "Stereo patch refinement must recover subpixel metric disparity");
  const cv::Mat blank(image.size(), CV_8U, cv::Scalar(255));
  const auto original = right;
  Check(
      !keyframe::StereoPhotometricRefiner().Refine({blank, blank}, left,
                                                   right) &&
          right == original,
      "Textureless stereo refinement must fail without corrupting LK fallback");
}
void ParallelFrontendWorkMatchesSerial() {
  const Camera camera{400, 400, 320, 240, .11};
  cv::Mat left(240, 320, CV_8U), right;
  cv::RNG random(23);
  random.fill(left, cv::RNG::UNIFORM, 0, 255);
  cv::GaussianBlur(left, left, {5, 5}, 1.2);
  const cv::Mat warp = (cv::Mat_<double>(2, 3) << 1, 0, -9.5, 0, 1, 0);
  cv::warpAffine(left, right, warp, left.size(), cv::INTER_LINEAR);
  std::vector<cv::Point2f> corners;
  cv::goodFeaturesToTrack(left, corners, 240, .01, 8);
  std::vector<Observation> base;
  std::vector<Landmark> points;
  for (const auto& corner : corners) {
    if (corner.x < 20 || corner.y < 20 || corner.x >= left.cols - 20 ||
        corner.y >= left.rows - 20)
      continue;
    const int id = static_cast<int>(base.size());
    base.push_back({id, corner, corner.x - 9.5f, corner.y, 1});
    const double depth = 5;
    points.push_back(
        {Vector3((corner.x - camera.cx) * depth / camera.fx,
                 (corner.y - camera.cy) * depth / camera.fy, depth)});
  }
  Check(base.size() > 80, "Parallel test needs enough textured corners");
  FeatureParallelExecutor pool(4);
  StereoFrontend serial(camera, false);
  StereoFrontend parallel(camera, false, &pool);
  std::vector<Observation> serial_features = base;
  std::vector<Observation> parallel_features = base;
  serial.MatchStereo({left, right}, serial_features, false);
  parallel.MatchStereo({left, right}, parallel_features, false);
  Check(serial_features.size() == parallel_features.size(),
        "Parallel stereo matching must preserve feature count");
  int matched = 0;
  for (size_t i = 0; i < serial_features.size(); ++i) {
    Check(serial_features[i].pixel == parallel_features[i].pixel &&
              serial_features[i].right == parallel_features[i].right &&
              serial_features[i].right_y == parallel_features[i].right_y,
          "Parallel stereo matching must be bit-identical to serial");
    if (serial_features[i].right > 0) ++matched;
  }
  Check(matched > 50, "Parallel matching must retain enough valid features");

  StereoFrame host;
  host.id = 0;
  host.keyframe = true;
  host.observations = base;
  AnchorPatchTracker serial_anchors(camera);
  AnchorPatchTracker parallel_anchors(camera, &pool);
  serial_anchors.Remember(left, host);
  parallel_anchors.Remember(left, host);
  StereoFrame serial_current = host;
  StereoFrame parallel_current = host;
  serial_current.id = 1;
  parallel_current.id = 1;
  serial_anchors.Refine(left, serial_current, {host}, points);
  parallel_anchors.Refine(left, parallel_current, {host}, points);
  int refined = 0;
  for (size_t i = 0; i < base.size(); ++i) {
    Check(serial_current.observations[i].pixel ==
                  parallel_current.observations[i].pixel &&
              serial_current.observations[i].weight ==
                  parallel_current.observations[i].weight,
          "Parallel anchor refinement must be bit-identical to serial");
    if (serial_current.observations[i].weight != 1) ++refined;
  }
  Check(refined > 20, "Anchor refinement must actually update features");

  std::vector<int> serial_values(base.size()), parallel_values(base.size());
  pool.Run(base.size(), [&](size_t begin, size_t end) {
    for (size_t i = begin; i < end; ++i)
      parallel_values[i] = static_cast<int>(i * 3);
  });
  FeatureParallelExecutor single(1);
  single.Run(base.size(), [&](size_t begin, size_t end) {
    for (size_t i = begin; i < end; ++i)
      serial_values[i] = static_cast<int>(i * 3);
  });
  Check(serial_values == parallel_values,
        "Executor chunking must preserve deterministic output");
  bool threw = false;
  try {
    pool.Run(8, [](size_t, size_t) { throw std::runtime_error("worker"); });
  } catch (const std::runtime_error&) {
    threw = true;
  }
  Check(threw, "Executor must propagate worker exceptions");
}
}  // namespace
int main(int argc, char** argv) {
  try {
    cv::setNumThreads(1);
    cv::setRNGSeed(7);
    MetricScaleAndOutliers();
    RefinedPoseRecoversGeometricSupport();
    OrdinaryFrameJointRefinement();
    MultiviewAndPatchAlignment();
    StereoBrightnessAndSurfaceWarp();
    RelocalizationWithoutTemporalTracks();
    ParallelFrontendWorkMatchesSerial();
    if (argc > 1) CloseRangeRefinement(argv[1]);
    std::cout << "Metric stereo BA, robust tracking and temporal-track-free "
                 "recovery passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
