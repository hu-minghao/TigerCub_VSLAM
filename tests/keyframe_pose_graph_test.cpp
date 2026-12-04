#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/stereo_graph_correction.h"
#include "extras/vslam_keyframe_localization/stereo_pose_graph.h"

namespace {
using keyframe::CameraPose;
using keyframe::Landmark;
using keyframe::Observation;
using keyframe::StereoFrame;
using keyframe::StereoPoseGraphEdge;
using keyframe::Vector3;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

CameraPose Pose(const Vector3& center, const Vector3& axis, double angle) {
  CameraPose pose;
  pose.rotation = Eigen::AngleAxisd(angle, axis.normalized())
                      .toRotationMatrix()
                      .transpose();
  pose.translation = -pose.rotation * center;
  return pose;
}

StereoPoseGraphEdge Edge(int from, int to, const CameraPose& measurement,
                         bool loop = false, double translation_sigma = .05,
                         double rotation_sigma = .015) {
  StereoPoseGraphEdge edge;
  edge.from = from;
  edge.to = to;
  edge.measurement = measurement;
  edge.loop = loop;
  edge.translation_sigma_m = translation_sigma;
  edge.rotation_sigma_rad = rotation_sigma;
  return edge;
}

double RotationDistance(const CameraPose& a, const CameraPose& b) {
  return Eigen::AngleAxisd(a.rotation * b.rotation.transpose()).angle();
}

void RelativeMeasurementUsesWorldToCameraDirection() {
  const std::vector<CameraPose> truth = {
      Pose({1.2, -.7, 2.4}, {1, 2, -.5}, .65),
      Pose({2.1, .3, 3.2}, {-.3, 1, 2}, -.4),
      Pose({-.2, 1.1, 4.3}, {2, -1, 1}, .9)};
  std::vector<StereoPoseGraphEdge> edges;
  for (int i = 0; i < 2; ++i)
    edges.push_back(
        Edge(i, i + 1,
             keyframe::Compose(truth[i], keyframe::Inverse(truth[i + 1]))));
  const auto result = keyframe::OptimizeStereoPoseGraph(truth, edges);
  Check(result.usable && result.poses.size() == truth.size(),
        "A connected nonidentity graph must be usable");
  for (size_t i = 0; i < truth.size(); ++i) {
    Check((result.poses[i].translation - truth[i].translation).norm() < 1e-8 &&
              RotationDistance(result.poses[i], truth[i]) < 1e-8,
          "Z_ij = T_i inverse(T_j) must have zero residual at the input poses");
  }
}

void DriftedOdometryIsCorrectedByIndependentLoop() {
  std::vector<CameraPose> truth, drift;
  for (int i = 0; i < 5; ++i) {
    truth.push_back(Pose({static_cast<double>(i), 0, 0}, {0, 0, 1}, 0));
    drift.push_back(Pose({1.075 * i, .01 * i * i, 0}, {0, 0, 1}, .006 * i));
  }
  std::vector<StereoPoseGraphEdge> edges;
  for (int i = 0; i < 4; ++i) {
    // These measurements are exact for the accumulated-drift trajectory.
    edges.push_back(
        Edge(i, i + 1,
             keyframe::Compose(drift[i], keyframe::Inverse(drift[i + 1]))));
  }
  // The independent revisit measurement is generated from the true trajectory.
  edges.push_back(Edge(0, 4,
                       keyframe::Compose(truth[0], keyframe::Inverse(truth[4])),
                       true, .02, .01));
  const double before = (drift.back().Center() - truth.back().Center()).norm();
  const auto result = keyframe::OptimizeStereoPoseGraph(drift, edges);
  const double after =
      (result.poses.back().Center() - truth.back().Center()).norm();
  Check(result.usable && after < before * .35,
        "A correct loop must reduce endpoint drift against consistent drifted "
        "odometry");
  Check((result.poses.front().Center() - drift.front().Center()).norm() == 0 &&
            RotationDistance(result.poses.front(), drift.front()) == 0,
        "The first pose must remain exactly fixed as the graph gauge");
}

void RotationNearPiUsesShortestArc() {
  const Vector3 axis(1, -2, .7);
  const CameraPose fixed = Pose(Vector3::Zero(), {1, 0, 0}, 0);
  const double pi = std::acos(-1.0);
  const CameraPose measured = Pose(Vector3(0, 0, 0), axis, pi - .01);
  const CameraPose initial = Pose(Vector3(0, 0, 0), axis, pi + .025);
  const auto result = keyframe::OptimizeStereoPoseGraph(
      {fixed, initial},
      {Edge(0, 1, keyframe::Compose(fixed, keyframe::Inverse(measured)))});
  Check(result.usable && RotationDistance(result.poses[1], measured) < 1e-5,
        "Rotations on opposite sides of pi must converge over the short arc");
}

void HuberLimitsAnErroneousLoop() {
  const std::vector<CameraPose> truth = {Pose(Vector3(0, 0, 0), {0, 0, 1}, 0),
                                         Pose(Vector3(1, 0, 0), {0, 0, 1}, 0),
                                         Pose(Vector3(2, 0, 0), {0, 0, 1}, 0)};
  std::vector<StereoPoseGraphEdge> edges;
  edges.push_back(
      Edge(0, 1, keyframe::Compose(truth[0], keyframe::Inverse(truth[1]))));
  edges.push_back(
      Edge(1, 2, keyframe::Compose(truth[1], keyframe::Inverse(truth[2]))));
  CameraPose bad_loop =
      keyframe::Compose(truth[0], keyframe::Inverse(truth[2]));
  bad_loop.translation.x() += 20;
  edges.push_back(Edge(0, 2, bad_loop, true, .1, .01));
  const auto robust = keyframe::OptimizeStereoPoseGraph(truth, edges);
  edges.back().loop = false;
  const auto least_squares = keyframe::OptimizeStereoPoseGraph(truth, edges);
  const double robust_error =
      (robust.poses.back().Center() - truth.back().Center()).norm();
  const double least_squares_error =
      (least_squares.poses.back().Center() - truth.back().Center()).norm();
  Check(robust.usable && least_squares.usable &&
            robust_error < .2 * least_squares_error,
        "Huber loss on loop edges must limit one extreme false closure");
}

void InvalidGraphsAreRejectedAndSingleNodeIsDefined() {
  CameraPose identity;
  const auto single = keyframe::OptimizeStereoPoseGraph({identity}, {});
  Check(single.usable && single.poses.size() == 1 && single.initial_cost == 0 &&
            single.final_cost == 0,
        "A one-node graph without edges must return its pose unchanged");
  auto rejects = [](const std::vector<CameraPose>& poses,
                    const std::vector<StereoPoseGraphEdge>& edges) {
    try {
      (void)keyframe::OptimizeStereoPoseGraph(poses, edges);
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  };
  Check(rejects({}, {}), "An empty graph must be rejected");
  Check(rejects({identity, identity}, {}),
        "A disconnected graph must be rejected");
  Check(rejects({identity, identity}, {Edge(0, 1, identity, false, 0, .01)}),
        "A zero translation sigma must be rejected");
  Check(rejects({identity, identity},
                {Edge(0, 1, identity, false,
                      std::numeric_limits<double>::quiet_NaN(), .01)}),
        "A nonfinite translation sigma must be rejected");
  Check(rejects({identity, identity}, {Edge(0, 2, identity)}),
        "An out-of-range endpoint must be rejected");
  auto nonfinite = identity;
  nonfinite.translation.x() = std::numeric_limits<double>::quiet_NaN();
  Check(rejects({identity, nonfinite}, {Edge(0, 1, identity)}),
        "A nonfinite initial pose must be rejected");
  auto reflection = identity;
  reflection.rotation(0, 0) = -1;
  Check(rejects({identity, reflection}, {Edge(0, 1, identity)}),
        "A non-SO(3) initial rotation must be rejected");
}

void CancellationPropagatesWithoutMutatingInput() {
  std::vector<CameraPose> input = {Pose(Vector3::Zero(), {1, 0, 0}, 0),
                                   Pose(Vector3(1.1, .1, 0), {0, 0, 1}, .02)};
  const auto saved = input;
  const auto edge =
      Edge(0, 1, keyframe::Compose(input[0], keyframe::Inverse(input[1])));
  bool cancelled = false;
  try {
    (void)keyframe::OptimizeStereoPoseGraph(
        input, {edge}, 50, [] { throw std::runtime_error("cancelled"); });
  } catch (const std::runtime_error& error) {
    cancelled = std::string(error.what()) == "cancelled";
  }
  Check(cancelled, "A checkpoint exception must propagate from the solver");
  Check((input[0].translation - saved[0].translation).norm() == 0 &&
            (input[1].translation - saved[1].translation).norm() == 0,
        "Cancellation must not mutate the input trajectory");
}

class IterationCancellation final : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

void CancellationFromSolverCallbackPropagatesWithoutMutatingInput() {
  std::vector<CameraPose> input = {Pose(Vector3::Zero(), {1, 0, 0}, 0),
                                   Pose(Vector3(1.2, .1, 0), {0, 0, 1}, .08)};
  const auto saved = input;
  const auto measurement = Pose(Vector3(1, 0, 0), {0, 0, 1}, 0);
  const auto edge =
      Edge(0, 1, keyframe::Compose(input[0], keyframe::Inverse(measurement)));
  const std::string expected_message = "cancel from solver iteration";
  int checkpoint_calls = 0;
  bool caught_expected_exception = false;
  try {
    (void)keyframe::OptimizeStereoPoseGraph(input, {edge}, 50, [&] {
      ++checkpoint_calls;
      if (checkpoint_calls == 2) throw IterationCancellation(expected_message);
    });
  } catch (const IterationCancellation& error) {
    caught_expected_exception = error.what() == expected_message;
  }
  Check(checkpoint_calls >= 2,
        "The checkpoint must run at entry and from a Ceres iteration");
  Check(caught_expected_exception,
        "The original cancellation exception type and message must propagate");
  for (size_t i = 0; i < input.size(); ++i) {
    Check((input[i].translation - saved[i].translation).norm() == 0 &&
              (input[i].rotation - saved[i].rotation).norm() == 0,
          "Solver callback cancellation must leave every input pose unchanged");
  }
}

void ApplyCorrectionPreservesHostAndAnchorRelativeMotion() {
  std::vector<StereoFrame> frames(3);
  frames[0].id = 0;
  frames[0].keyframe = true;
  frames[0].anchor = 0;
  frames[1].id = 1;
  frames[1].anchor = 0;
  frames[2].id = 2;
  frames[2].keyframe = true;
  frames[2].anchor = 2;
  frames[0].pose = Pose({.2, -.1, .4}, {1, 2, 1}, .3);
  frames[1].pose = Pose({.8, .15, .6}, {-.2, 1, .5}, -.2);
  frames[2].pose = Pose({2.4, .3, .7}, {1, -1, 2}, .45);
  frames[1].from_anchor = CameraPose{};  // Deliberately stale.
  frames[0].observations = {{0, {10, 20}, 30, 40, .5F}};
  frames[1].observations = {{0, {11, 21}, 31, 41, .6F}};
  frames[2].observations = {{0, {12, 22}, 32, 42, .7F},
                            {1, {52, 62}, 72, 82, .8F}};
  std::vector<Landmark> points = {
      {Vector3(1.2, -.4, 5.5)},
      {Vector3(-.3, .8, 4.2)},
      {Vector3(8, 9, 10)}};  // Orphan point remains in its old world frame.
  const auto old_frames = frames;
  const auto old_points = points;
  const std::vector<CameraPose> corrected = {
      Pose({.5, -.3, .2}, {1, 1, -1}, -.1),
      Pose({2.1, .6, 1.1}, {2, -1, .5}, .7)};
  const auto before_observations = frames;
  auto project = [](const CameraPose& pose, const Vector3& point) {
    return pose.Transform(point);
  };
  const Vector3 host_before =
      project(old_frames[0].pose, old_points[0].position);
  const auto relative_rotation_before =
      old_frames[1].pose.rotation * old_frames[0].pose.rotation.transpose();
  const auto relative_translation_before =
      old_frames[1].pose.translation -
      relative_rotation_before * old_frames[0].pose.translation;
  keyframe::ApplyStereoPoseGraphCorrection({0, 2}, corrected, frames, points);
  const Vector3 host_after = project(frames[0].pose, points[0].position);
  const auto expected_rotation =
      relative_rotation_before * corrected[0].rotation;
  const auto expected_translation =
      relative_rotation_before * corrected[0].translation +
      relative_translation_before;
  Check((host_after - host_before).norm() < 1e-10,
        "A point's earliest keyframe projection must remain unchanged");
  Check(
      (frames[1].pose.rotation - expected_rotation).norm() < 1e-10 &&
          (frames[1].pose.translation - expected_translation).norm() < 1e-10 &&
          relative_translation_before.norm() > .1 &&
          Eigen::AngleAxisd(relative_rotation_before).angle() > .1,
      "Ordinary pose must retain its nonzero rotation and translation from "
      "anchor");
  const Vector3 expected_second =
      keyframe::Inverse(corrected[1])
          .Transform(old_frames[2].pose.Transform(old_points[1].position));
  Check((points[1].position - expected_second).norm() < 1e-10,
        "A point hosted by the second keyframe must use that corrected pose");
  Check((points[2].position - old_points[2].position).norm() == 0,
        "A point without a keyframe observation must remain untouched");
  Check(frames[0].anchor == 0 && frames[2].anchor == 2 &&
            frames[0].from_anchor.translation.norm() == 0 &&
            frames[2].from_anchor.translation.norm() == 0 &&
            (frames[0].from_anchor.rotation - keyframe::Matrix3::Identity())
                    .norm() == 0 &&
            (frames[2].from_anchor.rotation - keyframe::Matrix3::Identity())
                    .norm() == 0,
        "Keyframes must remain self-anchored with identity relative pose");
  for (size_t f = 0; f < frames.size(); ++f) {
    Check(frames[f].observations.size() ==
              before_observations[f].observations.size(),
          "Correction cannot change observation counts");
    for (size_t i = 0; i < frames[f].observations.size(); ++i) {
      const auto& a = frames[f].observations[i];
      const auto& b = before_observations[f].observations[i];
      Check(a.point == b.point && a.pixel.x == b.pixel.x &&
                a.pixel.y == b.pixel.y && a.right == b.right &&
                a.right_y == b.right_y && a.weight == b.weight,
            "Correction must preserve observation IDs and telemetry");
    }
  }
}

void InvalidCorrectionIsAtomic() {
  std::vector<StereoFrame> frames(2);
  frames[0].id = 0;
  frames[0].keyframe = true;
  frames[0].anchor = 0;
  frames[1].id = 1;
  frames[1].anchor = 8;
  frames[0].pose.translation.x() = 1;
  frames[1].pose.translation.y() = 2;
  frames[0].observations = {{0, {1, 2}, 3, 4, .5F}};
  std::vector<Landmark> points = {{Vector3(1, 2, 3)}};
  const auto saved_frames = frames;
  const auto saved_points = points;
  const auto valid = std::vector<CameraPose>{CameraPose{}};
  bool rejected = false;
  try {
    keyframe::ApplyStereoPoseGraphCorrection({0}, valid, frames, points);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected &&
            frames[0].pose.translation.x() ==
                saved_frames[0].pose.translation.x() &&
            frames[1].pose.translation.y() ==
                saved_frames[1].pose.translation.y() &&
            (points[0].position - saved_points[0].position).norm() == 0,
        "An invalid ordinary-frame anchor must reject without partial writes");
  frames = saved_frames;
  frames[1].anchor = 0;
  frames[0].observations[0].point = 10;
  const auto invalid_observation_frames = frames;
  rejected = false;
  try {
    keyframe::ApplyStereoPoseGraphCorrection({0}, valid, frames, points);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected &&
            frames[0].pose.translation.x() ==
                saved_frames[0].pose.translation.x() &&
            (points[0].position - saved_points[0].position).norm() == 0 &&
            frames[0].observations[0].point ==
                invalid_observation_frames[0].observations[0].point,
        "An invalid point ID must reject without changing poses or points");
  frames = saved_frames;
  frames[1].anchor = 0;
  auto nonfinite = valid;
  nonfinite[0].translation.z() = std::numeric_limits<double>::infinity();
  rejected = false;
  try {
    keyframe::ApplyStereoPoseGraphCorrection({0}, nonfinite, frames, points);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected &&
            frames[0].pose.translation.x() ==
                saved_frames[0].pose.translation.x() &&
            (points[0].position - saved_points[0].position).norm() == 0,
        "A nonfinite corrected pose must reject atomically");
  rejected = false;
  try {
    keyframe::ApplyStereoPoseGraphCorrection({0, 0}, {valid[0], valid[0]},
                                             frames, points);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  Check(rejected &&
            frames[0].pose.translation.x() ==
                saved_frames[0].pose.translation.x() &&
            (points[0].position - saved_points[0].position).norm() == 0,
        "Duplicate keyframes must reject without partial correction");
}
}  // namespace

int main() {
  try {
    RelativeMeasurementUsesWorldToCameraDirection();
    DriftedOdometryIsCorrectedByIndependentLoop();
    RotationNearPiUsesShortestArc();
    HuberLimitsAnErroneousLoop();
    InvalidGraphsAreRejectedAndSingleNodeIsDefined();
    CancellationPropagatesWithoutMutatingInput();
    CancellationFromSolverCallbackPropagatesWithoutMutatingInput();
    ApplyCorrectionPreservesHostAndAnchorRelativeMotion();
    InvalidCorrectionIsAtomic();
    std::cout << "Pose graph optimization and atomic correction passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
