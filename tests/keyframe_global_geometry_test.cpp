#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/feature_parallel.h"
#include "extras/vslam_keyframe_localization/stereo_loop_geometry.h"
#include "extras/vslam_keyframe_localization/stereo_loop_geometry_refinement.h"
#include "extras/vslam_keyframe_localization/stereo_model_context.h"

namespace {
using keyframe::Camera;
using keyframe::CameraPose;
using keyframe::LoopFeatures;
using keyframe::Matrix3;
using keyframe::StereoMapFusion;
using keyframe::Vector3;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

cv::Mat Descriptors(int count) {
  cv::Mat descriptors(count, 32, CV_8U);
  cv::RNG random(0x6a09e667);
  random.fill(descriptors, cv::RNG::UNIFORM, 0, 256);
  return descriptors;
}

void PerturbDescriptor(cv::Mat& descriptors, int row) {
  auto* bytes = descriptors.ptr<unsigned char>(row);
  const int first_bit = row % 256;
  const int second_bit = (row + 73) % 256;
  bytes[first_bit / 8] ^= static_cast<unsigned char>(1U << (first_bit % 8));
  bytes[second_bit / 8] ^= static_cast<unsigned char>(1U << (second_bit % 8));
}

cv::Point2f Project(const Camera& camera, const Vector3& point) {
  return {static_cast<float>(camera.fx * point.x() / point.z() + camera.cx),
          static_cast<float>(camera.fy * point.y() / point.z() + camera.cy)};
}

struct Fixture {
  Camera camera{500, 500, 320, 240, .12};
  LoopFeatures reference;
  LoopFeatures current;
  CameraPose current_from_reference;

  explicit Fixture(int count = 100) {
    reference.frame = 12;
    current.frame = 73;
    reference.image_size = current.image_size = {640, 480};
    reference.descriptors = Descriptors(count);
    current.descriptors = reference.descriptors.clone();
    for (int i = 0; i < count; ++i) PerturbDescriptor(current.descriptors, i);
    reference.keypoints.resize(count);
    current.keypoints.resize(count);
    reference.observations.resize(count);
    current.observations.resize(count);
    reference.camera_points.resize(count);
    current.camera_points.resize(count);
    reference.depth_valid.assign(count, 1);
    current.depth_valid.assign(count, 1);
    current_from_reference.rotation =
        (Eigen::AngleAxisd(.08, Vector3::UnitZ()) *
         Eigen::AngleAxisd(-.11, Vector3::UnitY()) *
         Eigen::AngleAxisd(.04, Vector3::UnitX()))
            .toRotationMatrix();
    current_from_reference.translation = Vector3(.18, -.07, .035);
    for (int i = 0; i < count; ++i) {
      const int column = i % 10;
      const int row = (i / 10) % 8;
      Vector3 point((column - 4.5) * .24, (row - 3.5) * .19,
                    3.0 + .035 * (i % 17));
      const Vector3 moved = current_from_reference.Transform(point);
      reference.camera_points[i] = point;
      current.camera_points[i] = moved;
      const cv::Point2f ref_pixel = Project(camera, point);
      const cv::Point2f cur_pixel = Project(camera, moved);
      const float ref_right = static_cast<float>(
          ref_pixel.x - camera.fx * camera.baseline / point.z());
      const float cur_right = static_cast<float>(
          cur_pixel.x - camera.fx * camera.baseline / moved.z());
      reference.keypoints[i] = cv::KeyPoint(ref_pixel, 1.0F);
      current.keypoints[i] = cv::KeyPoint(cur_pixel, 1.0F);
      reference.observations[i] = {-1, ref_pixel, ref_right, ref_pixel.y};
      current.observations[i] = {-1, cur_pixel, cur_right, cur_pixel.y};
    }
  }
};

void RecoversRawFisheyeRelativePose() {
  Fixture fixture;
  using namespace keyframe;
  const CameraCalibration calibration{CameraProjection::kKannalaBrandt4,
                                      640,
                                      480,
                                      {210, 205, 320, 240},
                                      {.025, -.003, .0004, 0}};
  Eigen::Matrix4d left = Eigen::Matrix4d::Identity(), right = left;
  right.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(.09, Vector3::UnitX()).toRotationMatrix();
  right.topRightCorner<3, 1>() = Vector3(.16, .015, .008);
  auto context = std::make_shared<const StereoModelContext>(
      calibration, calibration, left, right);
  for (size_t i = 0; i < fixture.reference.camera_points.size(); ++i) {
    fixture.reference.camera_points[i].x() *= 2.7;
    fixture.reference.camera_points[i].y() *= 2.7;
    fixture.current.camera_points[i] = fixture.current_from_reference.Transform(
        fixture.reference.camera_points[i]);
    for (auto* features : {&fixture.reference, &fixture.current}) {
      Eigen::Vector2d l, r;
      const auto& point = features->camera_points[i];
      Check(context->rig().ProjectLeft(point, l) &&
                context->rig().ProjectRight(point, r),
            "synthetic model must see the point in both views");
      cv::Point2f pixel(l.x(), l.y());
      features->observations[i] = {-1, pixel, static_cast<float>(r.x()),
                                   static_cast<float>(r.y())};
      features->keypoints[i] = cv::KeyPoint(pixel, 1);
    }
  }
  StereoMapFusion fusion;
  const auto verify = [&] {
    return VerifyStereoLoop(context->nominalCamera(), fixture.reference,
                            fixture.current, fusion, {}, nullptr, context);
  };
  const auto found = verify();
  Check(found.accepted &&
            found.current_from_reference.translation.isApprox(
                fixture.current_from_reference.translation, .005) &&
            found.current_from_reference.rotation.isApprox(
                fixture.current_from_reference.rotation, .005),
        "raw stereo loop must recover model-relative pose: " + found.reason);
  for (auto& observation : fixture.current.observations)
    observation.right_y += 15;
  Check(!verify().accepted, "Wrong raw right-image rows must reject the loop");
}

void RecoversIndependentRelativePose() {
  Fixture fixture;
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(result.accepted, "Well-supported stereo revisit must be accepted");
  Check(result.reference == fixture.reference.frame &&
            result.current == fixture.current.frame,
        "Result must retain both frame endpoints");
  Check((result.current_from_reference.translation -
         fixture.current_from_reference.translation)
                .norm() < .01,
        "Pose translation must map reference camera points into current");
  Check((result.current_from_reference.rotation -
         fixture.current_from_reference.rotation)
                .norm() < .005,
        "Pose rotation must preserve noncommuting rotation order");
  Check(result.inliers >= 40 &&
            result.pairs.size() == static_cast<size_t>(result.inliers),
        "Accepted result must expose its unique verified stereo pairs");
  const auto& constraint = result.constraint;
  Check(constraint.reference == fixture.reference.frame &&
            constraint.current == fixture.current.frame &&
            constraint.reference_timestamp == fixture.reference.timestamp &&
            constraint.current_timestamp == fixture.current.timestamp &&
            constraint.matches == result.matches &&
            constraint.inliers == result.inliers && constraint.accepted &&
            constraint.reason == "accepted" && constraint.coverage > 0 &&
            constraint.median_reprojection_px >= 0 &&
            constraint.information_diagonal[0] > 0 &&
            constraint.information_diagonal[3] > 0,
        "Unified loop constraint must carry verified endpoint evidence");
}

void CountsMissingDepthInMatchRatio() {
  Fixture fixture;
  for (int i = 40; i < 100; ++i) {
    fixture.reference.depth_valid[i] = 0;
    fixture.current.depth_valid[i] = 0;
  }
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(result.matches == 100 && !result.accepted &&
            result.inliers * 2 < result.matches,
        "Missing depth matches must remain in the ratio denominator");
}

void RejectsNarrowSpatialCoverage() {
  Fixture fixture;
  for (int i = 0; i < 100; ++i) {
    Vector3 point(-.3 + .006 * i, -.15 + .003 * ((i * 37) % 100),
                  4.0 + .001 * i);
    const Vector3 moved = fixture.current_from_reference.Transform(point);
    fixture.reference.camera_points[i] = point;
    fixture.current.camera_points[i] = moved;
    const auto ref_pixel = Project(fixture.camera, point);
    const auto cur_pixel = Project(fixture.camera, moved);
    fixture.reference.keypoints[i].pt = ref_pixel;
    fixture.current.keypoints[i].pt = cur_pixel;
    fixture.reference.observations[i].pixel = ref_pixel;
    fixture.current.observations[i].pixel = cur_pixel;
    fixture.reference.observations[i].right = static_cast<float>(
        ref_pixel.x - fixture.camera.fx * fixture.camera.baseline / point.z());
    fixture.current.observations[i].right = static_cast<float>(
        cur_pixel.x - fixture.camera.fx * fixture.camera.baseline / moved.z());
    fixture.reference.observations[i].right_y = ref_pixel.y;
    fixture.current.observations[i].right_y = cur_pixel.y;
  }
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(!result.accepted && result.reason.find("coverage") != std::string::npos,
        "Collinear points must fail the image coverage requirement: " +
            result.reason + " (" + std::to_string(result.inliers) + "/" +
            std::to_string(result.matches) + ")");
}

void RejectsRepeatedCanonicalFeatures() {
  Fixture fixture;
  StereoMapFusion fusion;
  std::vector<keyframe::Landmark> points(2);
  std::vector<keyframe::StereoFrame> frames(2);
  frames[0].observations.push_back({0, {100.0F, 100.0F}, 90.0F});
  frames[1].observations.push_back({1, {100.5F, 100.0F}, 90.0F});
  fusion.Apply(frames, points, 1, {{0, {100.0F, 100.0F}, 90.0F}});
  for (int i = 0; i < 2; ++i) {
    fixture.reference.observations[i].point = i;
    fixture.current.observations[i].point = i;
  }
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(result.matches == 99 && result.accepted,
        "Repeated canonical map IDs count once while remaining geometry can "
        "pass");
}

void UnmappedFeaturesRemainUniqueAndInvalidDescriptorsReject() {
  Fixture fixture;
  StereoMapFusion fusion;
  auto result = keyframe::VerifyStereoLoop(fixture.camera, fixture.reference,
                                           fixture.current, fusion);
  Check(result.matches == 100,
        "Unmapped -1 IDs must be distinguished by feature index");
  fixture.current.descriptors = cv::Mat::zeros(100, 16, CV_8U);
  result = keyframe::VerifyStereoLoop(fixture.camera, fixture.reference,
                                      fixture.current, fusion);
  Check(!result.accepted &&
            result.reason.find("invalid feature") != std::string::npos,
        "Wrong descriptor width must be rejected without throwing");
}

void ToleratesRandomDescriptorOutliers() {
  Fixture fixture;
  cv::Mat original = fixture.current.descriptors.clone();
  for (int i = 0; i < 25; ++i) {
    original.row((i + 1) % 25).copyTo(fixture.current.descriptors.row(i));
    PerturbDescriptor(fixture.current.descriptors, i);
  }
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(result.accepted && result.matches == 100 && result.inliers >= 40 &&
            result.inliers <= 80 && result.inliers < result.matches,
        "Geometric outliers must reach matches and be removed from inliers");
}

void RejectsRepeatedDescriptors() {
  Fixture fixture;
  for (int i = 0; i < 100; ++i)
    fixture.current.descriptors.row(0).copyTo(
        fixture.current.descriptors.row(i));
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(!result.accepted && result.matches < 40,
        "Repeated descriptors must not manufacture unique correspondences");
}

void RejectsBadRightVerticalMeasurementsInBothFrames() {
  StereoMapFusion fusion;
  Fixture current_bad;
  for (auto& observation : current_bad.current.observations)
    observation.right_y += 2.0F;
  const auto current_result = keyframe::VerifyStereoLoop(
      current_bad.camera, current_bad.reference, current_bad.current, fusion);
  Check(!current_result.accepted &&
            current_result.reason.find("median reprojection") !=
                std::string::npos,
        "Current right-image vertical residual must participate in geometry: " +
            current_result.reason);

  Fixture reference_bad;
  for (auto& observation : reference_bad.reference.observations)
    observation.right_y += 2.0F;
  const auto reference_result =
      keyframe::VerifyStereoLoop(reference_bad.camera, reference_bad.reference,
                                 reference_bad.current, fusion);
  Check(
      !reference_result.accepted &&
          reference_result.reason.find("median reprojection") !=
              std::string::npos,
      "Reference right-image vertical residual must participate in geometry: " +
          reference_result.reason);
}

void RejectsNonFiniteAndOutOfBoundsRightMeasurements() {
  Fixture fixture;
  StereoMapFusion fusion;
  fixture.reference.observations[0].right_y =
      std::numeric_limits<float>::quiet_NaN();
  auto result = keyframe::VerifyStereoLoop(fixture.camera, fixture.reference,
                                           fixture.current, fusion);
  Check(!result.accepted && result.reason.find("invalid") != std::string::npos,
        "Non-finite right measurement must be rejected as invalid input");

  fixture = Fixture();
  fixture.current.observations[0].right_y = 480.0F;
  result = keyframe::VerifyStereoLoop(fixture.camera, fixture.reference,
                                      fixture.current, fusion);
  Check(!result.accepted && result.reason.find("invalid") != std::string::npos,
        "Out-of-bounds right measurement must be rejected as invalid input");
}

void RejectsNegativeStereoDepth() {
  Fixture fixture;
  for (auto& point : fixture.reference.camera_points) point.z() *= -1.0;
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(!result.accepted,
        "Negative stereo depth cannot contribute a valid bidirectional PnP");
}

void EnforcesPerMatchRightViewReprojectionGate() {
  Fixture fixture;
  fixture.current.observations[0].right_y += 3.0F;
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(result.accepted &&
            std::none_of(
                result.pairs.begin(), result.pairs.end(),
                [](const auto& pair) { return pair.current_feature == 0; }),
        "A right-view residual over 2.5 px must remove that feature pair");
}

void RejectsIndependentDirectionalDepthDisagreement() {
  Fixture fixture;
  for (int i = 0; i < 100; ++i) {
    fixture.current.camera_points[i] *= 1.4;
    fixture.current.observations[i].right =
        static_cast<float>(fixture.current.observations[i].pixel.x -
                           fixture.camera.fx * fixture.camera.baseline /
                               fixture.current.camera_points[i].z());
  }
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(!result.accepted &&
            result.reason.find("inconsistency") != std::string::npos,
        "Independent forward and reverse metric estimates must detect scale "
        "disagreement");
}

void AddStereoNoise(Fixture& fixture) {
  cv::RNG random(0x719);
  for (int i = 0; i < 100; ++i) {
    auto perturb = [&] { return static_cast<float>(random.gaussian(.2)); };
    for (auto* observation : {&fixture.reference.observations[i],
                              &fixture.current.observations[i]}) {
      observation->pixel.x += perturb();
      observation->pixel.y += perturb();
      observation->right += perturb();
      observation->right_y += perturb();
    }
  }
}

std::array<double, 4> StereoResidual(const Camera& camera, const Vector3& point,
                                     const keyframe::Observation& observation) {
  const double u = camera.fx * point.x() / point.z() + camera.cx;
  const double v = camera.fy * point.y() / point.z() + camera.cy;
  return {u - observation.pixel.x, v - observation.pixel.y,
          u - camera.fx * camera.baseline / point.z() - observation.right,
          v - observation.right_y};
}

double OneWayObjective(const Camera& camera,
                       const std::vector<Vector3>& source_points,
                       const std::vector<keyframe::Observation>& observations,
                       const CameraPose& pose) {
  double sum = 0.0;
  for (size_t i = 0; i < source_points.size(); ++i) {
    const Vector3 point = pose.Transform(source_points[i]);
    if (!point.allFinite() || point.z() <= 0)
      return std::numeric_limits<double>::infinity();
    for (double residual : StereoResidual(camera, point, observations[i]))
      sum += residual * residual;
  }
  return sum;
}

double FourViewObjective(
    const Camera& camera, const std::vector<Vector3>& reference_points,
    const std::vector<keyframe::Observation>& reference_observations,
    const std::vector<Vector3>& current_points,
    const std::vector<keyframe::Observation>& current_observations,
    const CameraPose& pose) {
  CameraPose inverse;
  inverse.rotation = pose.rotation.transpose();
  inverse.translation = -inverse.rotation * pose.translation;
  return OneWayObjective(camera, reference_points, current_observations, pose) +
         OneWayObjective(camera, current_points, reference_observations,
                         inverse);
}

double RotationError(const Matrix3& expected, const Matrix3& actual) {
  return Eigen::AngleAxisd(expected.transpose() * actual).angle();
}

CameraPose InversePose(const CameraPose& pose) {
  CameraPose inverse;
  inverse.rotation = pose.rotation.transpose();
  inverse.translation = -inverse.rotation * pose.translation;
  return inverse;
}

CameraPose PerturbPose(const CameraPose& pose) {
  CameraPose perturbed;
  perturbed.rotation =
      pose.rotation *
      Eigen::AngleAxisd(.05, Vector3::UnitX()).toRotationMatrix();
  perturbed.translation = pose.translation + Vector3(.1, -.08, .05);
  return perturbed;
}

void DirectionalRefinersImproveFromPerturbedPoses() {
  Fixture fixture;
  AddStereoNoise(fixture);
  std::vector<keyframe::Observation> reference_observations,
      current_observations;
  reference_observations.reserve(100);
  current_observations.reserve(100);
  for (int i = 0; i < 100; ++i) {
    reference_observations.push_back(fixture.reference.observations[i]);
    current_observations.push_back(fixture.current.observations[i]);
  }

  const CameraPose true_forward = fixture.current_from_reference;
  const CameraPose true_reverse = InversePose(true_forward);
  const CameraPose initial_forward = PerturbPose(true_forward);
  const auto forward = keyframe::loop_geometry_internal::RefineStereoPose(
      fixture.camera, fixture.reference.camera_points, current_observations,
      initial_forward, {});
  Check(forward.usable, "Forward stereo refinement must be usable");
  const double forward_before =
      OneWayObjective(fixture.camera, fixture.reference.camera_points,
                      current_observations, initial_forward);
  const double forward_after =
      OneWayObjective(fixture.camera, fixture.reference.camera_points,
                      current_observations, forward.pose);
  Check(
      forward_after < .1 * forward_before &&
          (forward.pose.translation - true_forward.translation).norm() < .02 &&
          RotationError(true_forward.rotation, forward.pose.rotation) < .01,
      "Forward refinement must reduce measured stereo error and recover the "
      "pose");

  const CameraPose initial_reverse = PerturbPose(true_reverse);
  const auto reverse = keyframe::loop_geometry_internal::RefineStereoPose(
      fixture.camera, fixture.current.camera_points, reference_observations,
      initial_reverse, {});
  Check(reverse.usable, "Reverse stereo refinement must be usable");
  const double reverse_before =
      OneWayObjective(fixture.camera, fixture.current.camera_points,
                      reference_observations, initial_reverse);
  const double reverse_after =
      OneWayObjective(fixture.camera, fixture.current.camera_points,
                      reference_observations, reverse.pose);
  Check(
      reverse_after < .1 * reverse_before &&
          (reverse.pose.translation - true_reverse.translation).norm() < .02 &&
          RotationError(true_reverse.rotation, reverse.pose.rotation) < .01,
      "Reverse refinement must reduce measured stereo error and recover the "
      "pose");
}

void JointRefinerImprovesFromPerturbedPose() {
  Fixture fixture;
  AddStereoNoise(fixture);
  std::vector<keyframe::Observation> reference_observations,
      current_observations;
  for (int i = 0; i < 100; ++i) {
    reference_observations.push_back(fixture.reference.observations[i]);
    current_observations.push_back(fixture.current.observations[i]);
  }
  const CameraPose initial = PerturbPose(fixture.current_from_reference);
  const auto refined = keyframe::loop_geometry_internal::RefineFourViewPose(
      fixture.camera, fixture.reference.camera_points, reference_observations,
      fixture.current.camera_points, current_observations, initial, {});
  Check(refined.usable, "Joint four-view refinement must be usable");
  const double before = FourViewObjective(
      fixture.camera, fixture.reference.camera_points, reference_observations,
      fixture.current.camera_points, current_observations, initial);
  const double after = FourViewObjective(
      fixture.camera, fixture.reference.camera_points, reference_observations,
      fixture.current.camera_points, current_observations, refined.pose);
  Check(after < .1 * before &&
            (refined.pose.translation -
             fixture.current_from_reference.translation)
                    .norm() < .02 &&
            RotationError(fixture.current_from_reference.rotation,
                          refined.pose.rotation) < .01,
        "Joint refinement must reduce all-view error and recover from a bad "
        "initial pose");
}

void NoisyStereoMeasurementsAreRefined() {
  Fixture fixture;
  AddStereoNoise(fixture);
  StereoMapFusion fusion;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(result.accepted && (result.current_from_reference.translation -
                            fixture.current_from_reference.translation)
                                   .norm() < .04,
        "Four-view Ceres refinement must recover a noisy metric pose");
}

void CrossedCanonicalAliasesDoNotConsumeRejectedReferenceId() {
  Fixture fixture;
  StereoMapFusion fusion;
  std::vector<keyframe::Landmark> points(6);
  std::vector<keyframe::StereoFrame> frames(2);
  frames[0].observations = {{0, {100.0F, 100.0F}, 90.0F},
                            {2, {120.0F, 100.0F}, 110.0F}};
  frames[1].observations = {{1, {100.5F, 100.0F}, 90.0F},
                            {3, {120.5F, 100.0F}, 110.0F}};
  fusion.Apply(frames, points, 1,
               {{0, {100.0F, 100.0F}, 90.0F}, {2, {120.0F, 100.0F}, 110.0F}});
  fixture.reference.observations[0].point = 4;
  fixture.reference.observations[1].point = 2;
  fixture.reference.observations[2].point = 3;
  fixture.current.observations[0].point = 0;
  fixture.current.observations[1].point = 1;
  fixture.current.observations[2].point = 5;
  const auto result = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, fusion);
  Check(result.matches == 99 && result.accepted,
        "A rejected crossed alias pair must not consume the next valid "
        "reference ID");
}

void UnusableRefinementIsNotReportedAsIdentitySuccess() {
  const auto failed = keyframe::loop_geometry_internal::RefineStereoPose(
      Camera{500, 500, 320, 240, .12}, {}, {}, CameraPose{}, {});
  Check(!failed.usable,
        "Invalid refinement input must produce an explicit unusable status");
}

void RepresentativeReturnsCanonicalIdsAndPreservesUnknownIds() {
  StereoMapFusion fusion;
  std::vector<keyframe::Landmark> points(2);
  std::vector<keyframe::StereoFrame> frames(2);
  frames[0].observations.push_back({0, {100.0F, 100.0F}, 90.0F});
  frames[1].observations.push_back({1, {100.5F, 100.0F}, 90.0F});
  fusion.Apply(frames, points, 1, {{0, {100.0F, 100.0F}, 90.0F}});
  Check(fusion.Representative(0) == 0 && fusion.Representative(1) == 0,
        "Map aliases must resolve to their canonical representative");
  Check(fusion.Representative(-1) == -1 && fusion.Representative(7) == 7,
        "Unknown and unmapped IDs must retain identity");
}

void RestoresRngWhenCheckpointThrows() {
  Fixture fixture;
  StereoMapFusion fusion;
  const uint64_t state = cv::theRNG().state;
  int checkpoint_calls = 0;
  bool threw = false;
  try {
    keyframe::VerifyStereoLoop(fixture.camera, fixture.reference,
                               fixture.current, fusion, [&] {
                                 if (++checkpoint_calls == 2)
                                   throw std::runtime_error("cancel");
                               });
  } catch (const std::runtime_error&) {
    threw = true;
  }
  Check(threw && checkpoint_calls == 2,
        "Geometry checkpoint exception must propagate after RANSAC");
  Check(cv::theRNG().state == state,
        "Geometry must restore shared OpenCV RNG after cancellation");
}

void ParallelGeometryMatchesSerial() {
  Fixture fixture;
  StereoMapFusion serial_fusion;
  StereoMapFusion parallel_fusion;
  const auto serial = keyframe::VerifyStereoLoop(
      fixture.camera, fixture.reference, fixture.current, serial_fusion);
  keyframe::FeatureParallelExecutor pool(2);
  const auto parallel =
      keyframe::VerifyStereoLoop(fixture.camera, fixture.reference,
                                 fixture.current, parallel_fusion, {}, &pool);
  Check(serial.accepted == parallel.accepted &&
            serial.matches == parallel.matches &&
            serial.inliers == parallel.inliers &&
            serial.reason == parallel.reason,
        "Parallel geometry must preserve acceptance and counters");
  Check(serial.pairs.size() == parallel.pairs.size(),
        "Parallel geometry must preserve pair count");
  for (size_t i = 0; i < serial.pairs.size(); ++i)
    Check(serial.pairs[i].reference_feature ==
                  parallel.pairs[i].reference_feature &&
              serial.pairs[i].current_feature ==
                  parallel.pairs[i].current_feature &&
              serial.pairs[i].reference_point ==
                  parallel.pairs[i].reference_point &&
              serial.pairs[i].current_point == parallel.pairs[i].current_point,
          "Parallel geometry must preserve pair payload");
  Check((serial.current_from_reference.translation.array() ==
         parallel.current_from_reference.translation.array())
                .all() &&
            (serial.current_from_reference.rotation.array() ==
             parallel.current_from_reference.rotation.array())
                .all(),
        "Parallel geometry must preserve the relative pose exactly");
}
}  // namespace

int main() {
  try {
    RecoversIndependentRelativePose();
    RecoversRawFisheyeRelativePose();
    CountsMissingDepthInMatchRatio();
    RejectsNarrowSpatialCoverage();
    RejectsRepeatedCanonicalFeatures();
    UnmappedFeaturesRemainUniqueAndInvalidDescriptorsReject();
    ToleratesRandomDescriptorOutliers();
    RejectsRepeatedDescriptors();
    RejectsBadRightVerticalMeasurementsInBothFrames();
    RejectsNonFiniteAndOutOfBoundsRightMeasurements();
    RejectsNegativeStereoDepth();
    EnforcesPerMatchRightViewReprojectionGate();
    RejectsIndependentDirectionalDepthDisagreement();
    NoisyStereoMeasurementsAreRefined();
    DirectionalRefinersImproveFromPerturbedPoses();
    JointRefinerImprovesFromPerturbedPose();
    CrossedCanonicalAliasesDoNotConsumeRejectedReferenceId();
    UnusableRefinementIsNotReportedAsIdentitySuccess();
    RepresentativeReturnsCanonicalIdsAndPreservesUnknownIds();
    RestoresRngWhenCheckpointThrows();
    ParallelGeometryMatchesSerial();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  std::cout << "Global loop geometry tests passed\n";
}
