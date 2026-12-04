#include <cmath>
#include <iostream>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>

#include "extras/vslam_keyframe_localization/stereo_keyframe.h"
#include "keyframe_seed_fixture.h"

namespace {
using keyframe::Camera;
using keyframe::Landmark;
using keyframe::Observation;
using keyframe::StereoFrame;
using keyframe::StereoFrontend;
using keyframe::StereoImages;
using keyframe::StereoKeyframeInserter;
using keyframe::Vector3;

void Check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

bool SameObservation(const Observation& first, const Observation& second) {
  return first.point == second.point && first.pixel.x == second.pixel.x &&
         first.pixel.y == second.pixel.y && first.right == second.right &&
         first.right_y == second.right_y && first.weight == second.weight;
}

bool SameFrame(const StereoFrame& first, const StereoFrame& second) {
  if (first.id != second.id || first.timestamp != second.timestamp ||
      first.keyframe != second.keyframe || first.anchor != second.anchor ||
      first.status != second.status ||
      (first.pose.rotation - second.pose.rotation).norm() != 0 ||
      (first.pose.translation - second.pose.translation).norm() != 0 ||
      (first.from_anchor.rotation - second.from_anchor.rotation).norm() != 0 ||
      (first.from_anchor.translation - second.from_anchor.translation).norm() !=
          0 ||
      first.observations.size() != second.observations.size())
    return false;
  for (size_t i = 0; i < first.observations.size(); ++i)
    if (!SameObservation(first.observations[i], second.observations[i]))
      return false;
  return true;
}

void ThresholdsAndDepthClassification() {
  Check(StereoKeyframeInserter::ShouldInsert(99, 71),
        "99 tracked and 71 added near points must trigger");
  Check(!StereoKeyframeInserter::ShouldInsert(100, 71),
        "100 tracked near points must not trigger");
  Check(!StereoKeyframeInserter::ShouldInsert(99, 70),
        "70 added near points must not trigger");

  const Camera camera{350, 350, 320, 240, .1};
  StereoKeyframeInserter inserter(camera);
  std::vector<Observation> observations;
  const float boundary_disparity = static_cast<float>(camera.fx / 35.0);
  observations.push_back({-1, {320, 240}, 320 - boundary_disparity});
  observations.push_back({-1, {320, 240}, -1});
  observations.push_back(
      {-1, {320, 240}, std::numeric_limits<float>::quiet_NaN()});
  observations.push_back({-1, {320, 240}, 321});
  Check(inserter.CountNear(observations) == 0,
        "35-baseline boundary, mono, NaN, and non-positive disparity are not "
        "near");

  bool rejected_range = false;
  try {
    inserter.CountNear(observations, observations.size() + 1);
  } catch (const std::out_of_range&) {
    rejected_range = true;
  }
  Check(rejected_range, "An invalid CountNear suffix start must throw");
}

void NearSupplyPromotesThroughOwner() {
  const Camera camera{350, 350, 320, 240, .1};
  cv::Mat left(480, 640, CV_8U);
  cv::RNG rng(12345);
  rng.fill(left, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(left, left, {3, 3}, .7);
  cv::Mat right;
  const cv::Mat transform = (cv::Mat_<double>(2, 3) << 1, 0, -18, 0, 1, 0);
  cv::warpAffine(left, right, transform, left.size(), cv::INTER_LINEAR,
                 cv::BORDER_CONSTANT, cv::Scalar(0));
  const StereoImages images{left, right};
  StereoFrame initial;
  initial.id = 1;
  initial.timestamp = 987654321;
  initial.pose.translation = Vector3(.03, -.02, .01);
  initial.anchor = 2;
  initial.from_anchor.rotation =
      Eigen::AngleAxisd(.1, Vector3::UnitX()).toRotationMatrix();
  initial.from_anchor.translation = Vector3(.2, -.1, .04);
  initial.status = "tracking";
  std::vector<Landmark> initial_points{{Vector3(0, 0, 4)}};
  initial.observations.push_back({0, {320, 240}, 302, 240, .7f});
  const StereoFrontend frontend(camera);
  const auto seeds = frontend.PrepareSeeds(images, initial, 110);
  std::vector<Observation> supply;
  for (const auto& seed : seeds) supply.push_back(seed.measurement);
  StereoKeyframeInserter inserter(camera);
  Check(inserter.CountNear(supply) > 70 &&
            StereoKeyframeInserter::ShouldInsert(
                inserter.CountNear(initial.observations),
                inserter.CountNear(supply)),
        "Synthetic near supply must satisfy the keyframe threshold");
  const auto factory = keyframe_test::SeedFactory(camera);
  keyframe::LocalMappingBackend owner(camera, {}, factory->session(), factory);
  StereoFrame previous;
  previous.keyframe = true;
  previous.anchor = 0;
  previous.observations = initial.observations;
  owner.Import({previous}, initial_points, {0});
  const auto promoted = keyframe_test::PromoteSeeds(owner, initial, seeds);
  const auto map = owner.Read();
  Check(promoted.keyframe && promoted.anchor == initial.id &&
            promoted.id == initial.id &&
            promoted.timestamp == initial.timestamp &&
            promoted.pose.rotation == initial.pose.rotation &&
            promoted.pose.translation == initial.pose.translation &&
            promoted.status == initial.status &&
            promoted.from_anchor.rotation == keyframe::Matrix3::Identity() &&
            promoted.from_anchor.translation == Vector3::Zero(),
        "owner must preserve frame identity/pose and establish its KF anchor");
  Check(promoted.observations.size() ==
                initial.observations.size() + seeds.size() &&
            map.points.size() == initial_points.size() + seeds.size() &&
            SameObservation(promoted.observations.front(),
                            initial.observations.front()) &&
            map.points.front().position == initial_points.front().position,
        "promotion must preserve the existing observation and point prefix");
  for (size_t i = 0; i < seeds.size(); ++i) {
    auto expected = seeds[i].measurement;
    expected.point = static_cast<int>(i + initial_points.size());
    Check(
        SameObservation(promoted.observations[i + 1], expected) &&
            (map.points[i + 1].position -
             initial.pose.rotation.transpose() *
                 (seeds[i].position - initial.pose.translation))
                    .norm() == 0,
        "owner must allocate suffix IDs in detector order with exact geometry");
  }
}

void SeedPreparationAndRejectedPromotionAreAtomic() {
  const Camera camera{350, 350, 320, 240, .1};
  cv::Mat left(480, 640, CV_8U);
  cv::RNG rng(54321);
  rng.fill(left, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(left, left, {3, 3}, .7);
  cv::Mat right;
  const cv::Mat transform = (cv::Mat_<double>(2, 3) << 1, 0, -4, 0, 1, 0);
  cv::warpAffine(left, right, transform, left.size(), cv::INTER_LINEAR,
                 cv::BORDER_CONSTANT, cv::Scalar(0));
  const StereoImages images{left, right};
  const StereoFrontend frontend(camera);
  StereoKeyframeInserter inserter(camera);

  StereoFrame far_frame;
  far_frame.id = 7;
  far_frame.timestamp = 123;
  far_frame.pose.translation.x() = .5;
  far_frame.observations.push_back({0, {320, 240}, 316});
  std::vector<Landmark> far_points{{Vector3(1, 2, 3)}};
  const auto far_frame_before = far_frame;
  const auto far_points_before = far_points;
  const auto far_seeds = frontend.PrepareSeeds(images, far_frame, 100);
  std::vector<Observation> far_supply;
  for (const auto& seed : far_seeds) far_supply.push_back(seed.measurement);
  Check(!far_supply.empty() && inserter.CountNear(far_supply) == 0 &&
            !StereoKeyframeInserter::ShouldInsert(
                inserter.CountNear(far_frame.observations),
                inserter.CountNear(far_supply)),
        "Far-only seed supply must reject the near-point insertion reason");
  Check(
      SameFrame(far_frame_before, far_frame) &&
          far_points.size() == far_points_before.size() &&
          (far_points[0].position - far_points_before[0].position).norm() == 0,
      "Rejected far-only trial must leave all real state unchanged");

  StereoFrame enough_frame;
  enough_frame.observations.resize(100);
  for (auto& observation : enough_frame.observations)
    observation = {-1, {320, 240}, 302};
  auto enough_points = std::vector<Landmark>{};
  const auto enough_before = enough_frame;
  Check(inserter.CountNear(enough_frame.observations) == 100 &&
            !StereoKeyframeInserter::ShouldInsert(100, 100) &&
            frontend.PrepareSeeds({}, enough_frame, 100).empty(),
        "A frame at the tracked-near threshold and target needs no seeds");
  Check(SameFrame(enough_before, enough_frame) && enough_points.empty(),
        "Threshold short circuit must be side-effect free");

  const StereoImages empty_images;
  StereoFrame full_target_frame;
  full_target_frame.observations.push_back({-1, {100, 100}, -1});
  const auto full_target_before = full_target_frame;
  std::vector<Landmark> full_target_points;
  Check(frontend.PrepareSeeds(empty_images, full_target_frame, 1).empty(),
        "A target already met must reject insertion");
  Check(SameFrame(full_target_before, full_target_frame) &&
            full_target_points.empty(),
        "A full target must preserve all frame and point state");

  StereoFrame nonpositive_target_frame;
  nonpositive_target_frame.observations.push_back({-1, {100, 100}, -1});
  const auto nonpositive_target_before = nonpositive_target_frame;
  std::vector<Landmark> nonpositive_target_points;
  for (const int target : {0, -1}) {
    Check(frontend.PrepareSeeds(empty_images, nonpositive_target_frame, target)
              .empty(),
          "A non-positive target must reject insertion");
    Check(SameFrame(nonpositive_target_before, nonpositive_target_frame) &&
              nonpositive_target_points.empty(),
          "A non-positive target must preserve all frame and point state");
  }
  const auto factory = keyframe_test::SeedFactory(camera);
  keyframe::LocalMappingBackend owner(camera, {}, factory->session(), factory);
  // Use a valid near fixture, then invalidate only the last item. No prefix
  // may become formal even though all previous seeds validate successfully.
  cv::Mat near_right;
  const cv::Mat near_transform = (cv::Mat_<double>(2, 3) << 1, 0, -18, 0, 1, 0);
  cv::warpAffine(left, near_right, near_transform, left.size());
  StereoFrame candidate;
  auto seeds = frontend.PrepareSeeds({left, near_right}, candidate, 110);
  Check(seeds.size() > 70, "atomicity fixture requires valid near seeds");
  seeds.back().measurement.point = 17;
  bool rejected = false;
  try {
    keyframe_test::PromoteSeeds(owner, candidate, seeds);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected && owner.Read().frames.empty() &&
            owner.Read().points.empty() && owner.CurrentToken().revision == 0,
        "invalid final seed must leave the complete formal map unchanged");
  keyframe::KeyframeProposal proposal;
  proposal.frame = candidate;
  proposal.seeds = frontend.PrepareSeeds({left, near_right}, candidate, 110);
  proposal.source = owner.CurrentToken();
  proposal.demand.requested = true;
  const auto admission = owner.Admit(std::move(proposal));
  Check(admission.ticket && owner.Cancel(*admission.ticket, "test rejection") &&
            owner.Read().frames.empty() && owner.Read().points.empty() &&
            owner.CurrentToken().revision == 0,
        "cancelled prepared supply must allocate no formal IDs");
}
}  // namespace

int main() {
  try {
    ThresholdsAndDepthClassification();
    NearSupplyPromotesThroughOwner();
    SeedPreparationAndRejectedPromotionAreAtomic();
    std::cout << "Stereo near keyframe checks passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
