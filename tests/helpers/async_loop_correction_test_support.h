#ifndef VSLAM_TESTS_ASYNC_LOOP_CORRECTION_TEST_SUPPORT_H_
#define VSLAM_TESTS_ASYNC_LOOP_CORRECTION_TEST_SUPPORT_H_

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "extras/vslam_keyframe_localization/async_loop_correction.h"

namespace keyframe {
struct RelocalizerTestPeer {
  static void Seed(Relocalizer& relocalizer,
                   const std::vector<int>& frame_ids) {
    relocalizer.entries_.clear();
    for (size_t i = 0; i < frame_ids.size(); ++i) {
      Relocalizer::Entry entry;
      entry.frame_id = frame_ids[i];
      entry.pose.translation.x() = 10.0 + i;
      entry.descriptors = cv::Mat(1, 4, CV_8U, cv::Scalar(20 + i)).clone();
      entry.point_ids = {static_cast<int>(i)};
      relocalizer.entries_.push_back(std::move(entry));
    }
  }

  static void Add(Relocalizer& relocalizer, int frame_id) {
    Relocalizer::Entry entry;
    entry.frame_id = frame_id;
    entry.descriptors = cv::Mat(1, 4, CV_8U, cv::Scalar(45)).clone();
    relocalizer.entries_.push_back(std::move(entry));
  }

  static size_t Size(const Relocalizer& relocalizer) {
    return relocalizer.entries_.size();
  }

  static int FrameId(const Relocalizer& relocalizer, size_t index) {
    return relocalizer.entries_.at(index).frame_id;
  }

  static CameraPose Pose(const Relocalizer& relocalizer, size_t index) {
    return relocalizer.entries_.at(index).pose;
  }

  static cv::Mat Descriptors(const Relocalizer& relocalizer, size_t index) {
    return relocalizer.entries_.at(index).descriptors.clone();
  }

  static std::vector<int> PointIds(const Relocalizer& relocalizer,
                                   size_t index) {
    return relocalizer.entries_.at(index).point_ids;
  }

  static void SetLastFrameId(Relocalizer& relocalizer, int frame_id) {
    relocalizer.entries_.back().frame_id = frame_id;
  }
};
}  // namespace keyframe

namespace {
using keyframe::AsyncLoopApplyTiming;
using keyframe::AsyncLoopProposal;
using keyframe::CameraPose;
using keyframe::Landmark;
using keyframe::LoopEvent;
using keyframe::LoopGeometryResult;
using keyframe::LoopPointPair;
using keyframe::Relocalizer;
using keyframe::StereoFrame;
using keyframe::StereoMapFusion;
using keyframe::Vector3;

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

CameraPose Pose(const Vector3& translation, const Vector3& axis, double angle) {
  CameraPose pose;
  pose.translation = translation;
  pose.rotation =
      Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
  return pose;
}

bool SamePose(const CameraPose& first, const CameraPose& second,
              double tolerance = 1e-10) {
  return (first.translation - second.translation).norm() <= tolerance &&
         (first.rotation - second.rotation).norm() <= tolerance;
}

LoopGeometryResult Geometry(int current = 2, int current_point = 1) {
  LoopGeometryResult geometry;
  geometry.reference = 0;
  geometry.current = current;
  geometry.accepted = true;
  geometry.current_from_reference = Pose({-.4, .1, .02}, {1, 2, 1}, .04);
  geometry.matches = 1;
  geometry.inliers = 1;
  geometry.pairs.push_back({4, 7, 0, current_point});
  return geometry;
}

AsyncLoopProposal MakeProposal(const std::vector<StereoFrame>& frames) {
  AsyncLoopProposal proposal;
  proposal.sequence = 1;
  proposal.base_epoch = 5;
  proposal.keyframe_ids = {0, 2};
  proposal.before_poses = {frames[0].pose, frames[2].pose};
  proposal.after_poses = {frames[0].pose,
                          Pose({-2.1, .31, .18}, {.2, 1, .5}, .21)};
  proposal.geometry = Geometry();
  proposal.solve.usable = true;
  proposal.solve.initial_cost = 9;
  proposal.solve.final_cost = 2;
  proposal.solve.iterations = 17;
  return proposal;
}

void Setup(std::vector<StereoFrame>& frames, std::vector<Landmark>& points,
           Relocalizer& relocalizer) {
  frames.resize(5);
  frames[0].id = 0;
  frames[0].keyframe = true;
  frames[0].anchor = 0;
  frames[0].pose = Pose({.2, -.1, .4}, {1, 2, 1}, .3);
  frames[1].id = 1;
  frames[1].anchor = 0;
  frames[1].pose =
      keyframe::Compose(Pose({.6, .2, .1}, {-.2, 1, .5}, -.16), frames[0].pose);
  frames[2].id = 2;
  frames[2].keyframe = true;
  frames[2].anchor = 2;
  frames[2].pose = Pose({2.4, .3, .7}, {1, -1, 2}, .45);
  frames[3].id = 3;
  frames[3].anchor = 2;
  frames[3].pose = keyframe::Compose(Pose({-.7, .16, .23}, {.1, .7, 1}, .11),
                                     frames[2].pose);
  frames[4].id = 4;
  frames[4].keyframe = true;
  frames[4].anchor = 4;
  frames[4].pose = Pose({3.5, .6, 1.0}, {.2, .8, -.5}, .57);

  points = {{{1.2, -.4, 5.5}}, {{-.3, .8, 4.2}}, {{.7, .1, 3.9}}, {{8, 9, 10}}};
  frames[0].observations = {{0, {100, 100}, 90, 100, 1}};
  frames[1].observations = {{0, {102, 100}, 92, 100, 1}};
  frames[2].observations = {{1, {100.5F, 100}, 90.5F, 100, 1}};
  frames[3].observations = {{1, {103, 101}, 93, 101, 1}};
  frames[4].observations = {{2, {120, 100}, 110, 100, 1}};
  keyframe::RelocalizerTestPeer::Seed(relocalizer, {0, 2, 4});
}

struct Snapshot {
  std::vector<StereoFrame> frames;
  std::vector<Landmark> points;
  std::vector<int> representatives;
  std::vector<int> cache_frame_ids;
  std::vector<CameraPose> cache_poses;
  std::vector<cv::Mat> cache_descriptors;
  std::vector<std::vector<int>> cache_point_ids;
  LoopEvent event;
  uint64_t epoch = 0;
};

Snapshot Capture(const std::vector<StereoFrame>& frames,
                 const std::vector<Landmark>& points,
                 const StereoMapFusion& fusion, const Relocalizer& relocalizer,
                 const LoopEvent& event, uint64_t epoch) {
  Snapshot snapshot;
  snapshot.frames = frames;
  snapshot.points = points;
  snapshot.event = event;
  snapshot.epoch = epoch;
  for (size_t i = 0; i < points.size(); ++i)
    snapshot.representatives.push_back(fusion.Representative(i));
  for (size_t i = 0; i < keyframe::RelocalizerTestPeer::Size(relocalizer);
       ++i) {
    snapshot.cache_frame_ids.push_back(
        keyframe::RelocalizerTestPeer::FrameId(relocalizer, i));
    snapshot.cache_poses.push_back(
        keyframe::RelocalizerTestPeer::Pose(relocalizer, i));
    snapshot.cache_descriptors.push_back(
        keyframe::RelocalizerTestPeer::Descriptors(relocalizer, i));
    snapshot.cache_point_ids.push_back(
        keyframe::RelocalizerTestPeer::PointIds(relocalizer, i));
  }
  return snapshot;
}

bool SameSnapshot(const Snapshot& expected,
                  const std::vector<StereoFrame>& frames,
                  const std::vector<Landmark>& points,
                  const StereoMapFusion& fusion, const Relocalizer& relocalizer,
                  const LoopEvent& event, uint64_t epoch) {
  if (expected.frames.size() != frames.size() ||
      expected.points.size() != points.size() || expected.epoch != epoch ||
      expected.event.stage != event.stage ||
      expected.event.reference != event.reference ||
      expected.event.current != event.current ||
      expected.event.reason != event.reason ||
      expected.event.accepted != event.accepted ||
      expected.event.score != event.score ||
      expected.event.matches != event.matches ||
      expected.event.inliers != event.inliers ||
      expected.event.correction_m != event.correction_m ||
      expected.event.correction_rad != event.correction_rad ||
      expected.event.initial_cost != event.initial_cost ||
      expected.event.final_cost != event.final_cost ||
      expected.event.iterations != event.iterations ||
      expected.event.iteration_limit != event.iteration_limit ||
      expected.representatives.size() != points.size() ||
      expected.cache_frame_ids.size() !=
          keyframe::RelocalizerTestPeer::Size(relocalizer))
    return false;
  for (size_t i = 0; i < frames.size(); ++i) {
    if (frames[i].id != expected.frames[i].id ||
        frames[i].keyframe != expected.frames[i].keyframe ||
        frames[i].anchor != expected.frames[i].anchor ||
        !SamePose(frames[i].pose, expected.frames[i].pose) ||
        frames[i].observations.size() != expected.frames[i].observations.size())
      return false;
    for (size_t j = 0; j < frames[i].observations.size(); ++j) {
      const auto& actual = frames[i].observations[j];
      const auto& captured = expected.frames[i].observations[j];
      if (actual.point != captured.point || actual.pixel != captured.pixel ||
          actual.right != captured.right ||
          actual.right_y != captured.right_y ||
          actual.weight != captured.weight)
        return false;
    }
  }
  for (size_t i = 0; i < points.size(); ++i)
    if ((points[i].position - expected.points[i].position).norm() > 1e-12 ||
        fusion.Representative(i) != expected.representatives[i])
      return false;
  for (size_t i = 0; i < expected.cache_frame_ids.size(); ++i) {
    if (keyframe::RelocalizerTestPeer::FrameId(relocalizer, i) !=
            expected.cache_frame_ids[i] ||
        !SamePose(keyframe::RelocalizerTestPeer::Pose(relocalizer, i),
                  expected.cache_poses[i]) ||
        keyframe::RelocalizerTestPeer::PointIds(relocalizer, i) !=
            expected.cache_point_ids[i])
      return false;
    const cv::Mat descriptors =
        keyframe::RelocalizerTestPeer::Descriptors(relocalizer, i);
    if (descriptors.size() != expected.cache_descriptors[i].size() ||
        cv::countNonZero(descriptors != expected.cache_descriptors[i]) != 0)
      return false;
  }
  return true;
}

}  // namespace

#endif  // VSLAM_TESTS_ASYNC_LOOP_CORRECTION_TEST_SUPPORT_H_
