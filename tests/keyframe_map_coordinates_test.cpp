#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/map_coordinates.h"
#include "extras/vslam_keyframe_localization/stereo_graph_correction.h"

namespace {
using keyframe::CameraPose;
using keyframe::FrozenAnchorRelation;
using keyframe::GraphCoordinateBasis;
using keyframe::Landmark;
using keyframe::MapCoordinateEpoch;
using keyframe::MapPointCoordinates;
using keyframe::MapPoseCoordinates;
using keyframe::Observation;
using keyframe::StereoFrame;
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

GraphCoordinateBasis Basis(int anchor, uint64_t epoch,
                           const CameraPose& graph_pose) {
  return {anchor, {7, epoch}, graph_pose};
}

bool SamePose(const CameraPose& first, const CameraPose& second) {
  return (first.rotation.array() == second.rotation.array()).all() &&
         (first.translation.array() == second.translation.array()).all();
}

bool ClosePose(const CameraPose& first, const CameraPose& second) {
  return (first.rotation - second.rotation).norm() < 1e-12 &&
         (first.translation - second.translation).norm() < 1e-12;
}

bool SameEpoch(const MapCoordinateEpoch& first,
               const MapCoordinateEpoch& second) {
  return first.session == second.session &&
         first.global_epoch == second.global_epoch;
}

bool SamePoseRecord(const MapPoseCoordinates& first,
                    const MapPoseCoordinates& second) {
  return first.anchor_id == second.anchor_id &&
         SameEpoch(first.cache_epoch, second.cache_epoch) &&
         SamePose(first.relative, second.relative) &&
         SamePose(first.world_cache, second.world_cache);
}

bool SamePointRecord(const MapPointCoordinates& first,
                     const MapPointCoordinates& second) {
  return first.anchor_id == second.anchor_id &&
         SameEpoch(first.cache_epoch, second.cache_epoch) &&
         (first.graph_position.array() == second.graph_position.array())
             .all() &&
         (first.world_cache.array() == second.world_cache.array()).all();
}

void SameEpochReadsUseCachedValuesExactly() {
  const auto graph = Pose(Vector3(.4, -.8, 1.1), Vector3(1, 2, -.3), .42);
  const auto basis = Basis(12, 3, graph);
  auto world_pose = Pose(Vector3(-1.4, .6, 2.7), Vector3(-.2, 1, 2), -.73);
  auto pose = keyframe::CaptureMapPose(world_pose, basis);
  const auto original_pose = pose.world_cache;
  for (int i = 0; i < 1000; ++i)
    Check(SamePose(keyframe::ResolveMapPose(pose, basis), original_pose),
          "Same-epoch pose reads must return the exact cached world pose");

  const Vector3 world_point(.123456789012345, -8.76543210987654,
                            3.14159265358979);
  const auto point = keyframe::CaptureMapPoint(world_point, basis);
  for (int i = 0; i < 1000; ++i)
    Check(
        (keyframe::ResolveMapPoint(point, basis).array() == world_point.array())
            .all(),
        "Same-epoch point reads must return the exact cached world value");
}

void GeneralNoncommutingCoordinatesMatchLegacyRelations() {
  const auto graph = Pose(Vector3(.8, -.3, 1.4), Vector3(1, 2, -.7), .51);
  const auto live_keyframe =
      Pose(Vector3(-.2, 1.1, .7), Vector3(-1, .4, 2), -.36);
  const auto ordinary = Pose(Vector3(-1.7, .2, 3.2), Vector3(2, -1, .5), .68);
  const auto graph_delta =
      Pose(Vector3(2.4, -.9, .3), Vector3(.5, -2, 1), -.44);
  const auto corrected_graph = keyframe::Compose(graph, graph_delta);
  const auto corrected_live = keyframe::Compose(
      keyframe::Compose(live_keyframe, keyframe::Inverse(graph)),
      corrected_graph);
  Check(!SamePose(live_keyframe, graph),
        "Synthetic live and graph poses must be distinct");
  Check(
      ClosePose(corrected_live, keyframe::Compose(live_keyframe, graph_delta)),
      "Graph-basis correction must equal the equivalent live-pose update");
  Check(
      !ClosePose(corrected_live, keyframe::Compose(graph_delta, live_keyframe)),
      "Synthetic poses must distinguish reversed noncommuting order");
  Check(!SamePose(corrected_live, corrected_graph),
        "Corrected live and graph poses must remain distinct");

  const Vector3 point(1.3, -2.2, 4.1);
  const auto old_basis = Basis(0, 2, graph);
  const auto next_basis = Basis(0, 3, corrected_graph);
  const auto keyframe_coordinates =
      keyframe::CaptureMapPose(live_keyframe, old_basis);
  const auto ordinary_coordinates =
      keyframe::CaptureMapPose(ordinary, old_basis);
  const auto point_coordinates = keyframe::CaptureMapPoint(point, old_basis);

  // Independent legacy oracle: old pose-graph correction starts from live
  // L/F/P.
  std::vector<StereoFrame> legacy_frames(2);
  legacy_frames[0].id = 0;
  legacy_frames[0].keyframe = true;
  legacy_frames[0].anchor = 0;
  legacy_frames[0].pose = live_keyframe;
  legacy_frames[0].observations.emplace_back();
  legacy_frames[0].observations.back().point = 0;
  legacy_frames[1].id = 1;
  legacy_frames[1].anchor = 0;
  legacy_frames[1].pose = ordinary;
  std::vector<Landmark> legacy_points = {{point}};
  const Vector3 legacy_point_formula =
      keyframe::Inverse(corrected_live)
          .Transform(live_keyframe.Transform(point));
  const CameraPose legacy_ordinary_formula = keyframe::Compose(
      keyframe::Compose(ordinary, keyframe::Inverse(live_keyframe)),
      corrected_live);
  keyframe::ApplyStereoPoseGraphCorrection({0}, {corrected_live}, legacy_frames,
                                           legacy_points);
  Check(ClosePose(legacy_frames[0].pose, corrected_live) &&
            (legacy_points[0].position - legacy_point_formula).norm() < 1e-12 &&
            ClosePose(legacy_frames[1].pose, legacy_ordinary_formula),
        "Legacy correction must follow inverse(L') L P and F inverse(L) L'");

  const CameraPose resolved_keyframe =
      keyframe::ResolveMapPose(keyframe_coordinates, next_basis);
  const CameraPose resolved_ordinary =
      keyframe::ResolveMapPose(ordinary_coordinates, next_basis);
  const Vector3 resolved_point =
      keyframe::ResolveMapPoint(point_coordinates, next_basis);
  Check(ClosePose(resolved_keyframe, legacy_frames[0].pose),
        "Resolved KF pose must match the independently run legacy correction");
  Check(ClosePose(resolved_ordinary, legacy_frames[1].pose),
        "Resolved ordinary pose must match legacy F inverse(L) L'");
  Check((resolved_point - legacy_points[0].position).norm() < 1e-12,
        "Resolved hosted point must match the legacy inverse(L') L P result");
}

void LocalWritesAndRehostingPreserveUnrelatedWorldValues() {
  const auto graph = Pose(Vector3(.5, -.4, 1.6), Vector3(1, -.3, 2), .47);
  const auto basis = Basis(3, 8, graph);
  const Vector3 point_world(-.3, 1.7, 5.2);
  const auto hosted_point = keyframe::CaptureMapPoint(point_world, basis);
  const auto ordinary_world =
      Pose(Vector3(2, .5, -.7), Vector3(-.2, 1, 1), .31);
  const auto ordinary = keyframe::CaptureMapPose(ordinary_world, basis);
  const auto frozen =
      keyframe::CaptureFrozenAnchorRelation(ordinary_world, graph, {7, 8});

  const auto moved_live = Pose(Vector3(.7, -.1, 1.8), Vector3(1, 1, -.5), -.23);
  const auto moved_kf = keyframe::CaptureMapPose(moved_live, basis);
  Check(SamePose(keyframe::ResolveMapPose(moved_kf, basis), moved_live),
        "A selected local pose write must replace the world value exactly");
  const Vector3 moved_point(-.8, 2.1, 4.7);
  const auto moved_point_coordinates =
      keyframe::CaptureMapPoint(moved_point, basis);
  Check((keyframe::ResolveMapPoint(moved_point_coordinates, basis).array() ==
         moved_point.array())
            .all(),
        "A selected local point write must replace the world value exactly");
  Check((keyframe::ResolveMapPoint(hosted_point, basis) - point_world).norm() ==
            0,
        "Moving a keyframe must not alter unrelated hosted point world output");
  Check(SamePose(keyframe::ResolveMapPose(ordinary, basis), ordinary_world),
        "Moving a keyframe must not alter ordinary frame world output");
  Check(SamePose(frozen.from_anchor,
                 keyframe::Compose(ordinary_world, keyframe::Inverse(graph))),
        "Frozen ordinary relation must retain its birth value through BA");

  const auto new_host = Pose(Vector3(-1.2, .8, 2), Vector3(.3, 1, -.5), .61);
  const auto rehosted =
      keyframe::RehostMapPoint(hosted_point, basis, Basis(9, 8, new_host));
  Check((rehosted.world_cache.array() == point_world.array()).all(),
        "Same-epoch rehost must carry the exact cached world point");
  Check(
      rehosted.anchor_id == 9 &&
          (rehosted.graph_position - new_host.Transform(point_world)).norm() ==
              0,
      "Rehost must bind graph coordinates to the selected new host");
  Check(
      (keyframe::ResolveMapPoint(rehosted, Basis(9, 8, new_host)) - point_world)
              .norm() == 0,
      "Same-epoch resolution after rehost must preserve exact world numbers");
}

void UnhostedPointsAndSequentialCorrectionsUseTheirOwnEpoch() {
  const Vector3 world(4.2, -1.9, .37);
  const MapCoordinateEpoch epoch{7, 0};
  const auto unhosted = keyframe::CaptureUnhostedMapPoint(world, epoch);
  const auto basis0 =
      Basis(2, 0, Pose(Vector3(.2, .7, -1), Vector3(1, .2, .4), .3));
  const auto correction1 = Pose(Vector3(1, -2, .5), Vector3(-.4, 1, 2), .56);
  const auto correction2 =
      Pose(Vector3(-.7, .2, 1.3), Vector3(1, -1, .2), -.38);
  const auto basis1 =
      Basis(2, 1, keyframe::Compose(basis0.graph_pose, correction1));
  const auto basis2 =
      Basis(2, 2, keyframe::Compose(basis1.graph_pose, correction2));
  Check((keyframe::ResolveMapPoint(unhosted, basis2) - world).norm() == 0,
        "Unhosted points must ignore valid graph corrections");

  const Vector3 hosted_world(-2.4, .6, 3.8);
  const auto hosted = keyframe::CaptureMapPoint(hosted_world, basis0);
  const Vector3 once =
      keyframe::Inverse(basis1.graph_pose)
          .Transform(basis0.graph_pose.Transform(hosted_world));
  const Vector3 twice =
      keyframe::Inverse(basis2.graph_pose)
          .Transform(basis0.graph_pose.Transform(hosted_world));
  Check((keyframe::ResolveMapPoint(hosted, basis1) - once).norm() < 1e-12,
        "First correction must apply in the cumulative graph basis");
  Check((keyframe::ResolveMapPoint(hosted, basis2) - twice).norm() < 1e-12,
        "Sequential corrections must retain the original graph coordinates");

  const auto tail_birth = Pose(Vector3(1.1, -.4, .2), Vector3(2, 1, -.4), .27);
  const auto inherited_right =
      Pose(Vector3(-.8, 1.4, .6), Vector3(-1, .2, 2), .33);
  const auto tail_basis0 = Basis(10, 1, tail_birth);
  const auto tail_basis1 =
      Basis(10, 2, keyframe::Compose(tail_birth, inherited_right));
  const auto tail_point = keyframe::CaptureMapPoint(hosted_world, tail_basis0);
  const auto expected_tail_world =
      keyframe::Inverse(tail_basis1.graph_pose)
          .Transform(tail_basis0.graph_pose.Transform(hosted_world));
  Check(
      (keyframe::ResolveMapPoint(tail_point, tail_basis1) - expected_tail_world)
              .norm() < 1e-12,
      "A tail must inherit the accumulated right correction after its birth "
      "epoch");
}

void FrozenRelationsRecaptureOnlyAtExplicitGlobalCorrection() {
  const auto ordinary_birth =
      Pose(Vector3(.3, -.9, 1.5), Vector3(1, .2, -.4), .48);
  const auto anchor_birth =
      Pose(Vector3(1.1, .4, -.2), Vector3(-.3, 1, 2), -.29);
  const auto frozen = keyframe::CaptureFrozenAnchorRelation(
      ordinary_birth, anchor_birth, {7, 5});
  const auto expected_birth =
      keyframe::Compose(ordinary_birth, keyframe::Inverse(anchor_birth));
  Check(SamePose(frozen.from_anchor, expected_birth),
        "Frozen relation capture must return F inverse(L)");
  const auto ba_anchor = Pose(Vector3(-.6, .8, 2), Vector3(1, -.4, .7), .17);
  Check(
      SamePose(frozen.from_anchor, expected_birth),
      "A local BA value write must leave the prior frozen relation unchanged");
  const auto pgo_ordinary = Pose(Vector3(2, -.3, .1), Vector3(.2, 1, 1), -.54);
  const auto accepted_correction =
      Pose(Vector3(.4, -1.2, .9), Vector3(1, 2, .5), .41);
  const auto pgo_anchor = keyframe::Compose(ba_anchor, accepted_correction);
  const FrozenAnchorRelation recaptured =
      keyframe::CaptureFrozenAnchorRelation(pgo_ordinary, pgo_anchor, {7, 6});
  Check(
      SamePose(recaptured.from_anchor,
               keyframe::Compose(pgo_ordinary, keyframe::Inverse(pgo_anchor))),
      "Accepted PGO must explicitly recapture the corrected relation");
  Check(!SamePose(recaptured.from_anchor, frozen.from_anchor) &&
            !SamePose(ba_anchor, anchor_birth),
        "A genuine anchor BA change must distinguish the unchanged birth "
        "relation");
}

template <typename Function>
void ThrowsInvalid(Function&& function, const std::string& message) {
  try {
    function();
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error(message);
}

void InvalidBasesEpochsAndHostsAreRejectedWithoutMutation() {
  const auto graph = Pose(Vector3(.2, .3, .4), Vector3(1, 2, 3), .2);
  const auto basis = Basis(5, 4, graph);
  const MapPoseCoordinates pose = keyframe::CaptureMapPose(graph, basis);
  const MapPoseCoordinates pose_before = pose;
  MapPoseCoordinates bad_pose;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPose(bad_pose, basis); },
                "A default map pose record must be rejected");
  bad_pose = pose;
  bad_pose.cache_epoch.session = 0;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPose(bad_pose, basis); },
                "A zero-session pose record must be rejected");
  bad_pose = pose;
  bad_pose.relative.translation.x() = std::numeric_limits<double>::quiet_NaN();
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPose(bad_pose, basis); },
                "A nonfinite pose value must be rejected");

  const MapPointCoordinates point =
      keyframe::CaptureMapPoint(Vector3(1, 2, 3), basis);
  const MapPointCoordinates point_before = point;
  MapPointCoordinates bad_point;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPoint(bad_point, basis); },
                "A default map point record must be rejected");
  bad_point = point;
  bad_point.cache_epoch.session = 0;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPoint(bad_point, basis); },
                "A zero-session point record must be rejected");
  bad_point = point;
  bad_point.graph_position.x() = std::numeric_limits<double>::infinity();
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPoint(bad_point, basis); },
                "A nonfinite graph point must be rejected");
  bad_point = point;
  bad_point.world_cache.y() = std::numeric_limits<double>::quiet_NaN();
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPoint(bad_point, basis); },
                "A nonfinite cached point must be rejected");
  bad_point = point;
  bad_point.anchor_id = -2;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPoint(bad_point, basis); },
                "A point anchor ID below -1 must be rejected");

  const auto wrong_host = Basis(6, 4, graph);
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPoint(point, wrong_host); },
                "A same-session, same-epoch wrong point host must be rejected");
  auto cross_session = Basis(5, 4, graph);
  cross_session.epoch.session = 8;
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPoint(point, cross_session); },
      "A same-anchor, same-epoch cross-session point must be rejected");
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPoint(point, Basis(5, 3, graph)); },
      "A stale point basis must be rejected");

  auto invalid_basis = basis;
  invalid_basis.anchor_id = -1;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPose(pose, invalid_basis); },
                "A negative pose basis ID must be rejected");
  invalid_basis = basis;
  invalid_basis.graph_pose.rotation(0, 0) = 2;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPose(pose, invalid_basis); },
                "A nonorthogonal pose basis must be rejected");
  invalid_basis = basis;
  invalid_basis.epoch.session = 0;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPose(pose, invalid_basis); },
                "A zero-session pose basis must be rejected");
  invalid_basis = basis;
  invalid_basis.graph_pose.rotation = Eigen::Matrix3d::Identity();
  invalid_basis.graph_pose.rotation(0, 0) = -1;
  ThrowsInvalid([&] { (void)keyframe::ResolveMapPose(pose, invalid_basis); },
                "A determinant-negative reflection basis must be rejected");
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPose(pose, Basis(6, 4, graph)); },
      "A same-epoch wrong pose host must be rejected");
  auto pose_cross_session = Basis(5, 4, graph);
  pose_cross_session.epoch.session = 8;
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPose(pose, pose_cross_session); },
      "A same-anchor, same-epoch cross-session pose must be rejected");
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPose(pose, Basis(5, 3, graph)); },
      "A stale pose basis must be rejected");
  ThrowsInvalid(
      [&] { (void)keyframe::RehostMapPoint(point, basis, Basis(6, 5, graph)); },
      "Rehost must reject unequal current epochs");

  const auto unhosted =
      keyframe::CaptureUnhostedMapPoint(Vector3(-1, 2, 3), basis.epoch);
  const auto unhosted_before = unhosted;
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPoint(unhosted, invalid_basis); },
      "An unhosted point must reject a reflection basis");
  auto unhosted_bad_id = basis;
  unhosted_bad_id.anchor_id = -1;
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPoint(unhosted, unhosted_bad_id); },
      "An unhosted point must reject an invalid basis ID");
  auto unhosted_zero_session = basis;
  unhosted_zero_session.epoch.session = 0;
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPoint(unhosted, unhosted_zero_session); },
      "An unhosted point must reject a zero-session basis");
  auto unhosted_cross_session = basis;
  unhosted_cross_session.epoch.session = 9;
  ThrowsInvalid(
      [&] {
        (void)keyframe::ResolveMapPoint(unhosted, unhosted_cross_session);
      },
      "An unhosted point must reject a cross-session basis");
  ThrowsInvalid(
      [&] { (void)keyframe::ResolveMapPoint(unhosted, Basis(5, 3, graph)); },
      "An unhosted point must reject a stale basis");

  Check(SamePoseRecord(pose, pose_before) &&
            SamePointRecord(point, point_before) &&
            SamePointRecord(unhosted, unhosted_before),
        "Rejected operations must preserve every source record field");
}
}  // namespace

int main() {
  try {
    SameEpochReadsUseCachedValuesExactly();
    GeneralNoncommutingCoordinatesMatchLegacyRelations();
    LocalWritesAndRehostingPreserveUnrelatedWorldValues();
    UnhostedPointsAndSequentialCorrectionsUseTheirOwnEpoch();
    FrozenRelationsRecaptureOnlyAtExplicitGlobalCorrection();
    InvalidBasesEpochsAndHostsAreRejectedWithoutMutation();
    std::cout << "Map coordinate tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
