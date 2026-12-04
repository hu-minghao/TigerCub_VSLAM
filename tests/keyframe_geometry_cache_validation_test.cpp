#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "extras/vslam_keyframe_localization/geometry_cache.h"

namespace {
using keyframe::CameraPose;
using keyframe::GeometryCorrection;
using keyframe::GeometryFrameCache;
using keyframe::GeometryPointCache;
using keyframe::MapCoordinateEpoch;
using keyframe::Vector3;

void Check(bool value, const std::string& message) {
  if (!value) throw std::runtime_error(message);
}

void ThrowsInvalid(const std::function<void()>& operation,
                   const std::string& message) {
  try {
    operation();
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error(message);
}

GeometryPointCache Point(int id = 4, int anchor = 2,
                         MapCoordinateEpoch epoch = {31, 8}) {
  GeometryPointCache value;
  value.point_id = id;
  value.last_seq = 1;
  value.revision = 1;
  value.coordinates.anchor_id = anchor;
  value.coordinates.cache_epoch = epoch;
  value.coordinates.world_cache = Vector3(1, 2, 3);
  value.coordinates.graph_position = Vector3(1, 2, 3);
  return value;
}

GeometryFrameCache Frame(int id = 4, bool keyframe = false, int anchor = 2,
                         MapCoordinateEpoch epoch = {31, 8}) {
  GeometryFrameCache value;
  value.frame_id = id;
  value.last_seq = 1;
  value.revision = 1;
  value.keyframe = keyframe;
  value.coordinates.anchor_id = anchor;
  value.coordinates.cache_epoch = epoch;
  value.frozen_from_anchor.epoch = epoch;
  return value;
}

GeometryCorrection MatchCorrection(uint64_t base = 7) {
  CameraPose before;
  CameraPose after;
  after.translation.x() = 1;
  return GeometryCorrection({31, base}, {0, 2}, {before, before},
                            {before, after});
}

void SameEpochKeyframeLiveAnchorIsWorldCache() {
  auto frame = Frame(2, true, 2);
  frame.coordinates.world_cache.translation.x() = 3;
  frame.source_anchor_pose.translation.x() = 8;
  const auto without_context =
      keyframe::ReadLegacyGeometryFrame(frame, {31, 8}, nullptr);
  Check(without_context.live_anchor_pose.translation.x() == 3,
        "Same-epoch keyframe live anchor must equal its world cache");
  const auto correction = MatchCorrection(7);
  const auto with_context =
      keyframe::ReadLegacyGeometryFrame(frame, {31, 8}, &correction);
  Check(with_context.live_anchor_pose.translation.x() == 3,
        "Matching context must preserve same-epoch keyframe world anchor");
}

void ComposedCorrectedPosesAreValidated() {
  constexpr double scale = 1.0 + 1.5e-7;
  CameraPose scaled;
  scaled.rotation *= scale;
  const GeometryCorrection correction(
      {31, 8}, {0, 2}, {CameraPose{}, CameraPose{}}, {CameraPose{}, scaled});
  GeometryPointCache point = Point();
  point.coordinates.world_cache.setZero();
  point.source_host_pose.rotation *= scale;
  Check((keyframe::ReadLegacyGeometryPoint(point, {31, 8}).world.array() ==
         Vector3::Zero().array())
            .all(),
        "sI source operand must be admitted by the 1e-6 proper-pose contract");
  const auto original = point;
  ThrowsInvalid(
      [&] { (void)correction.CorrectLiveAnchor(2, point.source_host_pose); },
      "Invalid composed proper pose must reject");
  ThrowsInvalid(
      [&] {
        (void)keyframe::ReadLegacyGeometryPoint(point, {31, 9}, &correction);
      },
      "Hosted point read must reject an invalid derived host pose");
  Check(point.point_id == original.point_id &&
            point.last_seq == original.last_seq &&
            point.revision == original.revision &&
            point.coordinates.anchor_id == original.coordinates.anchor_id &&
            point.coordinates.cache_epoch.session ==
                original.coordinates.cache_epoch.session &&
            point.coordinates.cache_epoch.global_epoch ==
                original.coordinates.cache_epoch.global_epoch &&
            (point.coordinates.world_cache.array() ==
             original.coordinates.world_cache.array())
                .all() &&
            (point.coordinates.graph_position.array() ==
             original.coordinates.graph_position.array())
                .all() &&
            (point.source_host_pose.rotation.array() ==
             original.source_host_pose.rotation.array())
                .all() &&
            (point.source_host_pose.translation.array() ==
             original.source_host_pose.translation.array())
                .all(),
        "Rejected derived pose must leave the input point unchanged");

  CameraPose huge;
  huge.translation.x() = std::numeric_limits<double>::max() * .75;
  CameraPose delta = huge;
  const GeometryCorrection overflow(
      {31, 8}, {0, 2}, {CameraPose{}, CameraPose{}}, {CameraPose{}, delta});
  ThrowsInvalid(
      [&] { (void)overflow.CorrectLiveAnchor(2, huge); },
      "Finite translation operands whose composition overflows reject");
}

void IndependentRecordValidationCasesReject() {
  const auto correction = MatchCorrection();
  auto p = Point();
  auto bad = p;
  bad.last_seq = 0;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(bad, {31, 8}); },
                "Zero point sequence rejects");
  bad = p;
  bad.point_id = -1;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(bad, {31, 8}); },
                "Negative point ID rejects");
  bad = p;
  bad.revision = 0;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(bad, {31, 8}); },
                "Zero point revision rejects");
  bad = p;
  bad.coordinates.cache_epoch.session = 0;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(bad, {31, 8}); },
                "Zero point cache session rejects");
  bad = p;
  bad.coordinates.anchor_id = -2;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(bad, {31, 8}); },
                "Point host below minus one rejects");
  bad = p;
  bad.coordinates.graph_position.x() = std::numeric_limits<double>::quiet_NaN();
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(bad, {31, 8}); },
                "Nonfinite graph position rejects");
  bad = p;
  bad.coordinates.world_cache.y() = std::numeric_limits<double>::infinity();
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(bad, {31, 8}); },
                "Nonfinite cached point rejects");
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(p, {0, 8}); },
                "Zero target session rejects");
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(p, {32, 8}); },
                "Cross-session target rejects");
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryPoint(p, {31, 9}); },
                "One-step stale read without correction rejects");
  auto hostless = Point(5, -1);
  hostless.source_host_pose.rotation(0, 0) = 2;
  ThrowsInvalid(
      [&] { (void)keyframe::ReadLegacyGeometryPoint(hostless, {31, 8}); },
      "Hostless same-epoch read still validates the unused source pose");

  auto f = Frame(4, false, 2);
  f.frame_id = -1;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Negative frame ID rejects");
  f = Frame(4, false, 2);
  f.last_seq = 0;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Zero frame sequence rejects");
  f = Frame(4, false, 2);
  f.revision = 0;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Zero frame revision rejects");
  f = Frame(4, true, 3);
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Keyframe anchor mismatch rejects");
  f = Frame(4, false, 4);
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Ordinary self-anchor rejects");
  f = Frame(4, false, -1);
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Negative frame anchor rejects");
  f = Frame(4, false, 2);
  f.coordinates.cache_epoch.session = 0;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Zero frame cache session rejects");
  f = Frame(4, false, 2);
  f.source_anchor_pose.rotation(0, 0) = 2;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Same-epoch frame validates unused source pose");
  f = Frame(4, false, 2);
  f.frozen_from_anchor.from_anchor.translation.x() =
      std::numeric_limits<double>::infinity();
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Invalid frozen relation rejects");
  f = Frame(4, false, 2);
  f.frozen_from_anchor.epoch.global_epoch = 7;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Frozen relation epoch mismatch rejects");
  f = Frame(4, false, 2);
  f.coordinates.world_cache.rotation(2, 2) = 2;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Invalid frame world pose rejects");
  f = Frame(4, false, 2);
  f.coordinates.relative.rotation(1, 1) = 2;
  ThrowsInvalid([&] { (void)keyframe::ReadLegacyGeometryFrame(f, {31, 8}); },
                "Invalid relative pose rejects");

  auto future = Point(4, 2, {31, 10});
  const auto target_nine = MatchCorrection(8);
  ThrowsInvalid(
      [&] {
        (void)keyframe::ReadLegacyGeometryPoint(future, {31, 9}, &target_nine);
      },
      "Future source rejects with an otherwise matching requested target");
  const auto matching = MatchCorrection(7);
  Check(keyframe::ReadLegacyGeometryPoint(p, {31, 8}, &matching).world.x() ==
            p.coordinates.world_cache.x(),
        "Matching supplied context is admitted on same-epoch read");
  const auto wrong = MatchCorrection(8);
  ThrowsInvalid(
      [&] { (void)keyframe::ReadLegacyGeometryPoint(p, {31, 8}, &wrong); },
      "Wrong supplied context rejects on same-epoch read");
  const GeometryCorrection gap({31, 8}, {0, 2}, {CameraPose{}, CameraPose{}},
                               {CameraPose{}, CameraPose{}});
  auto valid = Point();
  valid.coordinates.anchor_id = 1;
  ThrowsInvalid(
      [&] { (void)keyframe::ReadLegacyGeometryPoint(valid, {31, 9}, &gap); },
      "Unknown ID inside solved coverage rejects");
  const GeometryCorrection wrong_session({32, 7}, {0, 2},
                                         {CameraPose{}, CameraPose{}},
                                         {CameraPose{}, CameraPose{}});
  ThrowsInvalid(
      [&] {
        (void)keyframe::ReadLegacyGeometryPoint(p, {31, 8}, &wrong_session);
      },
      "Correction and target session mismatch rejects");
}

void InvalidProposalConstructionRejects() {
  const auto valid = CameraPose{};
  ThrowsInvalid([&] { GeometryCorrection bad({0, 0}, {0}, {valid}, {valid}); },
                "Zero-session proposal rejects");
  ThrowsInvalid(
      [&] {
        GeometryCorrection bad({31, std::numeric_limits<uint64_t>::max()}, {0},
                               {valid}, {valid});
      },
      "Maximum-epoch proposal rejects");
  ThrowsInvalid([&] { GeometryCorrection bad({31, 0}, {}, {}, {}); },
                "Empty proposal coverage rejects");
  ThrowsInvalid([&] { GeometryCorrection bad({31, 0}, {0}, {valid}, {}); },
                "Mismatched proposal arrays reject");
  ThrowsInvalid(
      [&] { GeometryCorrection bad({31, 0}, {-1}, {valid}, {valid}); },
      "Negative solved ID rejects");
  ThrowsInvalid(
      [&] {
        GeometryCorrection bad({31, 0}, {1, 1}, {valid, valid}, {valid, valid});
      },
      "Duplicate solved IDs reject");
  ThrowsInvalid(
      [&] {
        GeometryCorrection bad({31, 0}, {2, 1}, {valid, valid}, {valid, valid});
      },
      "Nonincreasing solved IDs reject");
  auto invalid = valid;
  invalid.rotation(0, 0) = 2;
  ThrowsInvalid(
      [&] { GeometryCorrection bad({31, 0}, {0}, {invalid}, {valid}); },
      "Invalid before pose rejects");
  ThrowsInvalid(
      [&] { GeometryCorrection bad({31, 0}, {0}, {valid}, {invalid}); },
      "Invalid after pose rejects");
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string mode = argc > 1 ? argv[1] : "all";
    if (mode == "all" || mode == "r1")
      SameEpochKeyframeLiveAnchorIsWorldCache();
    if (mode == "all" || mode == "r2") ComposedCorrectedPosesAreValidated();
    if (mode == "all" || mode == "r3") IndependentRecordValidationCasesReject();
    if (mode == "all" || mode == "r3") InvalidProposalConstructionRejects();
    std::cout << "geometry cache validation passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
