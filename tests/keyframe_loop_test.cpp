#include <algorithm>
#include <cmath>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <unordered_set>

#include "extras/vslam_keyframe_localization/stereo_joint.h"
#include "extras/vslam_keyframe_localization/stereo_local_map.h"
#include "extras/vslam_keyframe_localization/stereo_loop.h"
#include "extras/vslam_keyframe_localization/stereo_map_fusion.h"

namespace {
using keyframe::Camera;
using keyframe::CameraPose;
using keyframe::HistoricalLoopMatcher;
using keyframe::Landmark;
using keyframe::Observation;
using keyframe::StereoFrame;
using keyframe::StereoImages;
using keyframe::StereoMapFusion;
using keyframe::Vector3;
void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
Observation Observe(int id, const Vector3& point, const CameraPose& pose,
                    const Camera& camera) {
  const auto p = pose.Transform(point);
  const double u = camera.fx * p.x() / p.z() + camera.cx;
  return {id, cv::Point2f(u, camera.fy * p.y() / p.z() + camera.cy),
          static_cast<float>(u - camera.fx * camera.baseline / p.z())};
}
cv::Mat Shift(const cv::Mat& image, double x, double y = 0) {
  cv::Mat result;
  const cv::Mat transform = (cv::Mat_<double>(2, 3) << 1, 0, x, 0, 1, y);
  cv::warpAffine(image, result, transform, image.size(), cv::INTER_LINEAR);
  return result;
}
void HistoricalStereoVerification() {
  const Camera camera{400, 400, 320, 240, .1};
  cv::Mat image(480, 640, CV_8U);
  cv::RNG random(876);
  random.fill(image, cv::RNG::UNIFORM, 20, 220);
  cv::GaussianBlur(image, image, {5, 5}, .9);
  StereoFrame host, current;
  host.keyframe = true;
  current.id = 400;
  current.timestamp = 20000000000LL;
  current.pose.translation.x() = -.06;
  std::vector<Landmark> points;
  for (int y = 60; y <= 420; y += 40)
    for (int x = 60; x <= 580; x += 40) {
      const int index = points.size();
      points.push_back(
          {Vector3((x - camera.cx) * .01, (y - camera.cy) * .01, 4)});
      host.observations.push_back(
          Observe(index, points.back().position, host.pose, camera));
    }
  const StereoImages images{Shift(image, -5), Shift(image, -15)};
  HistoricalLoopMatcher matcher(camera);
  StereoFrame proposal;
  Check(matcher.Verify(image, images, host, current, points, proposal),
        "A genuine textured stereo revisit must pass geometric verification");
  Check(
      proposal.observations.size() >= 100 &&
          (proposal.pose.Center() - Vector3(.05, 0, 0)).norm() < 1e-3,
      "Historical stereo verification must recover the original metric frame");
  StereoImages bright;
  images.left.convertTo(bright.left, CV_8U, 1.1, 7);
  images.right.convertTo(bright.right, CV_8U, 1.1, 7);
  Check(matcher.Verify(image, bright, host, current, points, proposal),
        "Independent affine exposure must not erase a genuine revisit");
  cv::Mat unrelated(image.size(), CV_8U);
  random.fill(unrelated, cv::RNG::UNIFORM, 20, 220);
  cv::GaussianBlur(unrelated, unrelated, {5, 5}, .9);
  Check(!matcher.Verify(image, {unrelated, Shift(unrelated, -10)}, host,
                        current, points, proposal),
        "Unrelated texture must be rejected without a map update");
  Check(!matcher.Verify(image, {images.left, Shift(image, -35)}, host, current,
                        points, proposal),
        "A left-image match with incompatible stereo depth must be rejected");
  auto narrow = host;
  narrow.observations.erase(
      std::remove_if(narrow.observations.begin(), narrow.observations.end(),
                     [](const Observation& f) { return f.pixel.x > 180; }),
      narrow.observations.end());
  Check(!matcher.Verify(image, images, narrow, current, points, proposal),
        "Many inliers confined to one image strip must not establish a loop");
  std::vector<StereoFrame> history(21);
  history[0] = host;
  current.timestamp = 2000000000;
  keyframe::RecentMapTracker local_map(camera);
  local_map.Remember(image, host);
  StereoFrame partial = current;
  CameraPose expected;
  expected.translation.x() = -.05;
  for (size_t i = 0; i < points.size(); i += 2)
    partial.observations.push_back(
        Observe(i, points[i].position, expected, camera));
  const int added = local_map.Refine(images, partial, history, points);
  Check(added >= 40 && partial.observations.size() >= 100 &&
            (partial.pose.Center() - Vector3(.05, 0, 0)).norm() < 1e-3,
        "Recent covisible map search must recover temporally lost landmarks");
  std::unordered_set<int> unique;
  for (const auto& feature : partial.observations)
    Check(unique.insert(feature.point).second,
          "Local map reobservation cannot duplicate existing point identities");
  Check(local_map.Refine(images, partial, history, points) == 0,
        "Repeated local map observation must be idempotent");
}
void FusionAndMetricAdjustment() {
  const Camera camera{400, 400, 320, 240, .1};
  std::vector<Landmark> points;
  for (int i = 0; i < 80; ++i)
    points.push_back(
        {Vector3((i % 10 - 4.5) * .2, (i / 10 - 3.5) * .15, 3 + .1 * (i % 7))});
  for (int i = 0; i < 80; ++i)
    points.push_back({points[i].position + Vector3(.04, -.01, .02)});
  std::vector<StereoFrame> frames(4);
  std::vector<CameraPose> expected;
  for (int frame = 0; frame < 4; ++frame) {
    frames[frame].id = frame;
    frames[frame].pose.translation.x() = -.03 * frame;
    expected.push_back(frames[frame].pose);
    for (int i = 0; i < 80; ++i)
      frames[frame].observations.push_back(Observe(frame < 2 ? i : i + 80,
                                                   points[i].position,
                                                   frames[frame].pose, camera));
    if (frame >= 2) frames[frame].pose.translation += Vector3(-.04, .01, -.02);
  }
  std::vector<Observation> matches;
  for (int i = 0; i < 80; ++i)
    matches.push_back(Observe(i, points[i].position, expected[2], camera));
  StereoMapFusion fusion;
  const auto result = fusion.Apply(frames, points, 2, matches);
  Check(result.merged == 80 && result.added == 0,
        "Duplicate points from disjoint visits must be merged");
  Check(frames[3].observations[5].point == 5,
        "Fusion must rewrite every historical and future cached observation");
  const auto repeat = fusion.Apply(frames, points, 2, matches);
  Check(repeat.merged == 0 && repeat.added == 0,
        "Repeated loop application must be idempotent");
  const auto gauge = frames[0].pose;
  keyframe::JointStereoOptimizer(camera).Optimize(frames, points, 0, 30);
  for (int i = 0; i < 4; ++i) {
    Check((frames[i].pose.Center() - expected[i].Center()).norm() < 1e-4,
          "Fused stereo BA must recover the true metric trajectory");
    std::unordered_set<int> unique;
    for (const auto& feature : frames[i].observations)
      Check(unique.insert(feature.point).second,
            "An image cannot contain duplicate canonical observations");
  }
  Check((frames[0].pose.translation - gauge.translation).norm() == 0 &&
            (frames[0].pose.rotation - gauge.rotation).norm() == 0,
        "Loop refinement must preserve the fixed world gauge");
  fusion.Synchronize(points);
  Check((points[85].position - points[5].position).norm() == 0,
        "Retired relocalization indices must follow their optimized root");
  StereoFrame cached;
  cached.observations = {matches[5], matches[5]};
  cached.observations[0].point = 85;
  fusion.Canonicalize(cached);
  Check(cached.observations.size() == 1 && cached.observations[0].point == 5,
        "Cached descriptor indices must be canonicalized before tracking");
}
void ConflictingMapPoints() {
  std::vector<Landmark> points(3);
  std::vector<StereoFrame> frames(3);
  frames[0].observations = {{0, {50, 50}, 40}, {1, {100, 100}, 90}};
  frames[1].observations = {{1, {80, 80}, 70}};
  StereoMapFusion fusion;
  const auto result = fusion.Apply(frames, points, 1, {{0, {80, 80}, 70}});
  Check(result.merged == 0 && result.added == 0 && result.conflicts == 1 &&
            frames[1].observations[0].point == 1,
        "Points separately observed in one image must never be merged");
  const auto fresh = fusion.Apply(frames, points, 2, {{0, {60, 60}, 50}});
  Check(fresh.added == 1 && frames[2].observations[0].point == 0,
        "A new historical observation must retain its original map identity");
}
}  // namespace
int main() {
  try {
    cv::setNumThreads(1);
    cv::setRNGSeed(7);
    HistoricalStereoVerification();
    FusionAndMetricAdjustment();
    ConflictingMapPoints();
    std::cout
        << "Local-map stereo verification, safe fusion and metric BA passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
