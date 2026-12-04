#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "extras/vslam_keyframe_localization/geometry_cache.h"
#include "extras/vslam_keyframe_localization/stereo_graph_correction.h"

namespace {
using keyframe::CameraPose;
using keyframe::FrozenAnchorRelation;
using keyframe::GeometryCorrection;
using keyframe::GeometryFrameCache;
using keyframe::GeometryPointCache;
using keyframe::Landmark;
using keyframe::MapCoordinateEpoch;
using keyframe::MapPointCoordinates;
using keyframe::MapPoseCoordinates;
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

bool SamePose(const CameraPose& first, const CameraPose& second) {
  return (first.rotation.array() == second.rotation.array()).all() &&
         (first.translation.array() == second.translation.array()).all();
}

bool SameEpoch(const MapCoordinateEpoch& first,
               const MapCoordinateEpoch& second) {
  return first.session == second.session &&
         first.global_epoch == second.global_epoch;
}

bool SamePointCache(const GeometryPointCache& first,
                    const GeometryPointCache& second) {
  return first.point_id == second.point_id &&
         first.last_seq == second.last_seq &&
         first.revision == second.revision &&
         first.coordinates.anchor_id == second.coordinates.anchor_id &&
         SameEpoch(first.coordinates.cache_epoch,
                   second.coordinates.cache_epoch) &&
         (first.coordinates.graph_position.array() ==
          second.coordinates.graph_position.array())
             .all() &&
         (first.coordinates.world_cache.array() ==
          second.coordinates.world_cache.array())
             .all() &&
         SamePose(first.source_host_pose, second.source_host_pose);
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

GeometryCorrection Correction() {
  const auto before0 = Pose(Vector3(.2, -.3, .4), Vector3(1, 2, -.5), .31);
  const auto after0 = Pose(Vector3(-.7, .5, .1), Vector3(-.2, 1, 2), -.24);
  const auto before2 = Pose(Vector3(1.2, -.4, .8), Vector3(.3, 1, -.2), .57);
  const auto after2 = Pose(Vector3(-.6, 1.4, .2), Vector3(1, -.4, 2), -.38);
  return GeometryCorrection({31, 8}, {0, 2}, {before0, before2},
                            {after0, after2});
}

void ProposalRetainsGaugeCoveredAndDirectTailBranches() {
  const auto correction = Correction();
  Check(SameEpoch(correction.base_epoch(), {31, 8}) &&
            SameEpoch(correction.target_epoch(), {31, 9}),
        "Correction epochs must advance exactly once in the same session");
  const auto live = Pose(Vector3(2, -.8, 1.3), Vector3(.5, -.1, 1), .29);
  Check(SamePose(correction.CorrectLiveAnchor(0, live), live),
        "The first solved anchor must preserve the live pose bit for bit");
  const auto before = Pose(Vector3(1.2, -.4, .8), Vector3(.3, 1, -.2), .57);
  const auto after = Pose(Vector3(-.6, 1.4, .2), Vector3(1, -.4, 2), -.38);
  const auto expected = keyframe::Compose(
      live, keyframe::Compose(keyframe::Inverse(before), after));
  Check(SamePose(correction.CorrectLiveAnchor(2, live), expected),
        "Solved anchors must use the precomputed nested source operand");
  const auto tail_live = Pose(Vector3(-.3, .4, 2), Vector3(2, 1, .3), .41);
  Check(SamePose(correction.CorrectLiveAnchor(7, tail_live),
                 keyframe::Compose(
                     tail_live,
                     keyframe::Compose(keyframe::Inverse(before), after))),
        "Prepared tail IDs must use the direct last-solved delta");
  ThrowsInvalid([&] { (void)correction.CorrectLiveAnchor(1, live); },
                "An unknown ID inside solved coverage must be rejected");
  ThrowsInvalid([&] { (void)correction.CorrectLiveAnchor(-1, live); },
                "Negative anchor IDs must be rejected");
  auto invalid_live = live;
  invalid_live.rotation(0, 0) = std::numeric_limits<double>::quiet_NaN();
  ThrowsInvalid([&] { (void)correction.CorrectLiveAnchor(0, invalid_live); },
                "Every live pose must be validated before its branch");
}

GeometryPointCache PointRecord(int id, int anchor, const Vector3& world,
                               const CameraPose& host, uint64_t epoch = 8) {
  GeometryPointCache value;
  value.point_id = id;
  value.last_seq = 11;
  value.revision = 2;
  value.coordinates.anchor_id = anchor;
  value.coordinates.cache_epoch = {31, epoch};
  value.coordinates.world_cache = world;
  value.coordinates.graph_position = world;
  value.source_host_pose = host;
  return value;
}

GeometryFrameCache FrameRecord(int id, bool keyframe, int anchor,
                               const CameraPose& world,
                               const CameraPose& relative,
                               const CameraPose& source_anchor,
                               const CameraPose& frozen, uint64_t epoch = 8) {
  GeometryFrameCache value;
  value.frame_id = id;
  value.last_seq = 12;
  value.revision = 3;
  value.keyframe = keyframe;
  value.coordinates.anchor_id = anchor;
  value.coordinates.cache_epoch = {31, epoch};
  value.coordinates.relative = relative;
  value.coordinates.world_cache = world;
  value.frozen_from_anchor = {{31, epoch}, frozen};
  value.source_anchor_pose = source_anchor;
  return value;
}

void CacheReadsMatchUnchangedLegacyCorrectionExactly() {
  const auto correction = Correction();
  const auto host = Pose(Vector3(.4, -.7, 1.2), Vector3(1, -.3, 2), .23);
  const auto point_world = Vector3(1.1, -.5, 4.8);
  auto point_cache = PointRecord(5, 2, point_world, host);
  const auto tail_host = Pose(Vector3(-.8, .4, 1.7), Vector3(.2, 1, -.5), .39);
  const auto tail_world = Vector3(-1.3, .9, 3.6);
  auto tail_point_cache = PointRecord(6, 3, tail_world, tail_host);
  auto no_host_cache = PointRecord(7, -1, Vector3(.3, -.4, 2.2), host);
  const auto ordinary_world =
      Pose(Vector3(-1.2, .8, 3), Vector3(.2, 1, -.4), .34);
  const auto kf0 = Pose(Vector3(.7, -.2, .8), Vector3(-1, .5, 2), -.19);
  const auto relative =
      keyframe::Compose(ordinary_world, keyframe::Inverse(kf0));
  const auto frozen =
      keyframe::Compose(ordinary_world, keyframe::Inverse(host));
  auto ordinary_cache =
      FrameRecord(4, false, 2, ordinary_world, relative, host, frozen);
  const auto point_before = point_cache;
  const auto ordinary_before = ordinary_cache;

  std::vector<StereoFrame> frames(5);
  frames[0].id = 0;
  frames[0].keyframe = true;
  frames[0].anchor = 0;
  frames[0].pose = kf0;
  frames[1].id = 1;
  frames[1].anchor = 2;
  frames[1].pose = ordinary_world;
  frames[2].id = 2;
  frames[2].keyframe = true;
  frames[2].anchor = 2;
  frames[2].pose = host;
  frames[3].keyframe = true;
  frames[3].anchor = 3;
  frames[3].pose = tail_host;
  frames[4].anchor = 3;
  frames[4].pose = Pose(Vector3(.2, -.9, 2.3), Vector3(1, .4, -.2), .28);
  keyframe::Observation host_observation;
  host_observation.point = 0;
  frames[2].observations.push_back(host_observation);
  keyframe::Observation tail_observation;
  tail_observation.point = 1;
  frames[3].observations.push_back(tail_observation);
  std::vector<Landmark> points = {
      {point_world}, {tail_world}, {no_host_cache.coordinates.world_cache}};
  const auto before2 = Pose(Vector3(1.2, -.4, .8), Vector3(.3, 1, -.2), .57);
  const auto after2 = Pose(Vector3(-.6, 1.4, .2), Vector3(1, -.4, 2), -.38);
  // Reproduce the source async branches independently of GeometryCorrection.
  const auto corrected_host = keyframe::Compose(
      host, keyframe::Compose(keyframe::Inverse(before2), after2));
  const auto corrected_kf0 = kf0;
  const auto legacy_corrected_kf2 = corrected_host;
  const auto corrected_tail = keyframe::Compose(
      tail_host, keyframe::Compose(keyframe::Inverse(before2), after2));
  const auto tail_ordinary = frames[4].pose;
  keyframe::ApplyStereoPoseGraphCorrection(
      {0, 2, 3}, {corrected_kf0, legacy_corrected_kf2, corrected_tail}, frames,
      points);
  const auto legacy_point = points[0].position;
  const auto legacy_ordinary = frames[1].pose;
  const auto legacy_from_anchor = frames[1].from_anchor;
  const auto actual_point = keyframe::ReadLegacyGeometryPoint(
      point_cache, correction.target_epoch(), &correction);
  const auto actual_ordinary = keyframe::ReadLegacyGeometryFrame(
      ordinary_cache, correction.target_epoch(), &correction);
  const auto tail_value = keyframe::ReadLegacyGeometryPoint(
      tail_point_cache, correction.target_epoch(), &correction);
  const auto no_host_value = keyframe::ReadLegacyGeometryPoint(
      no_host_cache, correction.target_epoch(), &correction);
  auto gauge_cache = FrameRecord(0, true, 0, kf0, CameraPose{}, host, kf0);
  const auto gauge_value = keyframe::ReadLegacyGeometryFrame(
      gauge_cache, correction.target_epoch(), &correction);
  auto tail_frame_cache =
      FrameRecord(3, true, 3, tail_host, CameraPose{}, kf0, CameraPose{});
  const auto tail_frame_value = keyframe::ReadLegacyGeometryFrame(
      tail_frame_cache, correction.target_epoch(), &correction);
  auto tail_ordinary_cache = FrameRecord(4, false, 3, tail_ordinary,
                                         CameraPose{}, tail_host, CameraPose{});
  const auto tail_ordinary_value = keyframe::ReadLegacyGeometryFrame(
      tail_ordinary_cache, correction.target_epoch(), &correction);
  Check((actual_point.world.array() == legacy_point.array()).all(),
        "Hosted point read must match the actual correction function exactly");
  Check((tail_value.world.array() == points[1].position.array()).all() &&
            (no_host_value.world.array() == points[2].position.array()).all(),
        "Tail-hosted and no-host points must match actual Apply exactly");
  Check(SamePose(actual_ordinary.world, legacy_ordinary) &&
            SamePose(actual_ordinary.from_anchor, legacy_from_anchor) &&
            SamePose(actual_ordinary.live_anchor_pose, corrected_host),
        "Ordinary pose and frozen relation must match legacy operations");
  Check(
      SamePose(gauge_value.world, frames[0].pose) &&
          SamePose(tail_frame_value.world, frames[3].pose) &&
          SamePose(tail_ordinary_value.world, frames[4].pose) &&
          SamePose(tail_ordinary_value.from_anchor, frames[4].from_anchor),
      "Gauge, prepared tail KF and tail dependent match actual Apply exactly");
  Check(SamePointCache(point_cache, point_before) &&
            ordinary_cache.frame_id == ordinary_before.frame_id &&
            ordinary_cache.last_seq == ordinary_before.last_seq &&
            ordinary_cache.revision == ordinary_before.revision &&
            ordinary_cache.coordinates.anchor_id ==
                ordinary_before.coordinates.anchor_id &&
            SamePose(ordinary_cache.coordinates.world_cache,
                     ordinary_before.coordinates.world_cache) &&
            SamePose(ordinary_cache.coordinates.relative,
                     ordinary_before.coordinates.relative) &&
            SameEpoch(ordinary_cache.frozen_from_anchor.epoch,
                      ordinary_before.frozen_from_anchor.epoch) &&
            SamePose(ordinary_cache.frozen_from_anchor.from_anchor,
                     ordinary_before.frozen_from_anchor.from_anchor) &&
            SamePose(ordinary_cache.source_anchor_pose,
                     ordinary_before.source_anchor_pose),
        "Numerical reads must leave all supplied cache records unchanged");
}

void SameEpochAndPhysicalIdentityPreserveTheirDifferentSemantics() {
  const auto correction = Correction();
  const auto host =
      Pose(Vector3(std::ldexp(1.0, 54), 0, 0), Vector3(1, 0, 0), 0);
  const Vector3 point_world(1, 0, 0);
  auto point = PointRecord(1, 0, point_world, host);
  const auto same = keyframe::ReadLegacyGeometryPoint(point, {31, 8}, nullptr);
  Check((same.world.array() == point_world.array()).all() &&
            SamePose(same.live_anchor_pose, host),
        "Same-epoch reads must return the original cached world number");
  const auto corrected = keyframe::ReadLegacyGeometryPoint(
      point, correction.target_epoch(), &correction);
  Check(corrected.world.x() == 0,
        "Physical gauge operation must retain legacy round-trip loss");
  Check(point.coordinates.world_cache.x() == 1,
        "Physical reads must not rewrite their input cache");

  auto unhosted = PointRecord(8, -1, point_world, host);
  unhosted.coordinates.anchor_id = -1;
  const auto no_host = keyframe::ReadLegacyGeometryPoint(
      unhosted, correction.target_epoch(), &correction);
  Check((no_host.world.array() == point_world.array()).all() &&
            no_host.anchor_id == -1,
        "A physical correction must leave a no-host point world-fixed");
}

void FrameKindsAndSequentialMaterializationAreExplicit() {
  const auto first = Correction();
  auto keyframe_cache = FrameRecord(
      2, true, 2, Pose(Vector3(1, 2, 3), Vector3(1, .2, .3), .2), CameraPose{},
      Pose(Vector3(.1, .2, .3), Vector3(1, 0, 0), .1), CameraPose{});
  keyframe_cache.frozen_from_anchor.from_anchor = CameraPose{};
  const auto kf_value = keyframe::ReadLegacyGeometryFrame(
      keyframe_cache, first.target_epoch(), &first);
  Check(SamePose(kf_value.world,
                 first.CorrectLiveAnchor(
                     2, keyframe_cache.coordinates.world_cache)) &&
            SamePose(kf_value.from_anchor, CameraPose{}),
        "Keyframes use the physical live-anchor branch and identity relation");

  const auto world = Pose(Vector3(-.2, 1.4, 2.8), Vector3(.4, 1, -.2), .52);
  const auto anchor = Pose(Vector3(1.5, -.3, .7), Vector3(1, -.2, .5), -.33);
  const auto frozen = Pose(Vector3(.4, .2, -.6), Vector3(-.4, 1, 2), .27);
  auto frame = FrameRecord(9, false, 2, world,
                           Pose(Vector3(2, 1, -.4), Vector3(.2, 1, .6), .18),
                           anchor, frozen);
  const auto same = keyframe::ReadLegacyGeometryFrame(frame, {31, 8});
  Check(SamePose(same.world, world) && SamePose(same.from_anchor, frozen),
        "Same-epoch ordinary read must preserve its stored frozen value");

  auto point0 = PointRecord(7, 2, Vector3(-.3, .8, 4.1), anchor);
  const auto value1 =
      keyframe::ReadLegacyGeometryPoint(point0, first.target_epoch(), &first);
  GeometryPointCache point1 = point0;
  point1.coordinates.cache_epoch = value1.epoch;
  point1.coordinates.world_cache = value1.world;
  point1.source_host_pose = value1.live_anchor_pose;
  const GeometryCorrection second(
      {31, 9}, {0, 2},
      {Pose(Vector3(.3, -.2, .8), Vector3(1, 1, 0), .12),
       Pose(Vector3(.8, .1, -.4), Vector3(0, 1, 1), -.17)},
      {Pose(Vector3(-.4, .9, .2), Vector3(.2, 1, 2), -.26),
       Pose(Vector3(.2, -.5, 1.1), Vector3(1, -.3, 2), .38)});
  const auto value2 =
      keyframe::ReadLegacyGeometryPoint(point1, second.target_epoch(), &second);
  std::vector<StereoFrame> legacy_frames(3);
  legacy_frames[0].keyframe = true;
  legacy_frames[0].pose = Pose(Vector3(.3, -.2, .8), Vector3(1, 1, 0), .12);
  legacy_frames[1].anchor = 2;
  legacy_frames[1].pose = world;
  legacy_frames[2].keyframe = true;
  legacy_frames[2].pose = anchor;
  keyframe::Observation host_observation;
  host_observation.point = 0;
  legacy_frames[2].observations.push_back(host_observation);
  std::vector<Landmark> legacy_points = {{point0.coordinates.world_cache}};
  const auto first_before2 =
      Pose(Vector3(1.2, -.4, .8), Vector3(.3, 1, -.2), .57);
  const auto first_after2 =
      Pose(Vector3(-.6, 1.4, .2), Vector3(1, -.4, 2), -.38);
  const auto first_corrected2 = keyframe::Compose(
      anchor,
      keyframe::Compose(keyframe::Inverse(first_before2), first_after2));
  keyframe::ApplyStereoPoseGraphCorrection(
      {0, 2}, {legacy_frames[0].pose, first_corrected2}, legacy_frames,
      legacy_points);
  Check((value1.world.array() == legacy_points[0].position.array()).all(),
        "First cache materialization must match an independent legacy commit");
  const auto second_before2 =
      Pose(Vector3(.8, .1, -.4), Vector3(0, 1, 1), -.17);
  const auto second_after2 =
      Pose(Vector3(.2, -.5, 1.1), Vector3(1, -.3, 2), .38);
  const auto second_corrected2 = keyframe::Compose(
      legacy_frames[2].pose,
      keyframe::Compose(keyframe::Inverse(second_before2), second_after2));
  keyframe::ApplyStereoPoseGraphCorrection(
      {0, 2}, {legacy_frames[0].pose, second_corrected2}, legacy_frames,
      legacy_points);
  Check((value2.world.array() == legacy_points[0].position.array()).all(),
        "Materializing between commits must match repeated legacy correction");
  ThrowsInvalid(
      [&] {
        (void)keyframe::ReadLegacyGeometryPoint(point0, second.target_epoch(),
                                                &second);
      },
      "A two-epoch-stale cache must reject without intermediate "
      "materialization");
}

void ResolvedGeometrySurvivesHostChangesAndLaterAnchorBa() {
  CameraPose identity;
  CameraPose plus_two;
  plus_two.translation.x() = 2;
  const GeometryCorrection correction({31, 8}, {0, 1}, {identity, identity},
                                      {identity, plus_two});
  auto point = PointRecord(14, 1, Vector3::Zero(), identity);
  const auto completed = keyframe::ReadLegacyGeometryPoint(
      point, correction.target_epoch(), &correction);
  Check(completed.world.x() == -2,
        "Point must complete its old-host operation before a rebind");
  CameraPose plus_one;
  plus_one.translation.x() = 1;
  const GeometryCorrection new_host_correction(
      {31, 8}, {0, 4}, {identity, identity}, {identity, plus_one});
  auto incorrectly_reinterpreted =
      PointRecord(15, 4, Vector3::Zero(), identity);
  const auto wrong_host_value = keyframe::ReadLegacyGeometryPoint(
      incorrectly_reinterpreted, new_host_correction.target_epoch(),
      &new_host_correction);
  Check(wrong_host_value.world.x() == -1 && completed.world.x() == -2,
        "Old-host +2 and new-host +1 branches distinguish keep -2 from -1");

  GeometryPointCache rebound = point;
  rebound.coordinates.cache_epoch = completed.epoch;
  rebound.coordinates.world_cache = completed.world;
  rebound.coordinates.anchor_id = 4;
  rebound.source_host_pose = Pose(Vector3(3, -.2, 1), Vector3(1, .4, 2), .31);
  const auto rebound_value =
      keyframe::ReadLegacyGeometryPoint(rebound, completed.epoch);
  Check(rebound_value.world.x() == -2 && rebound_value.anchor_id == 4,
        "Rebinding after resolution must retain the old-host completed value");
  GeometryPointCache unhosted = rebound;
  unhosted.coordinates.anchor_id = -1;
  const auto unhosted_value =
      keyframe::ReadLegacyGeometryPoint(unhosted, completed.epoch);
  Check(unhosted_value.world.x() == -2 && unhosted_value.anchor_id == -1,
        "Dropping the last host after resolution must retain corrected world");

  const auto ba_before = Pose(Vector3(.4, -.2, .7), Vector3(1, .3, -.4), .21);
  const auto ba_after = Pose(Vector3(-.6, .5, .2), Vector3(-.2, 1, .7), -.32);
  const GeometryCorrection ba_correction({31, 8}, {0, 1}, {identity, ba_before},
                                         {identity, ba_after});
  const auto ba_world = Pose(Vector3(.8, -.3, 2.1), Vector3(.2, 1, -.5), .37);
  std::vector<StereoFrame> legacy_frames(3);
  legacy_frames[0].keyframe = true;
  legacy_frames[0].pose = identity;
  legacy_frames[1].keyframe = true;
  legacy_frames[1].pose = identity;
  legacy_frames[2].anchor = 1;
  legacy_frames[2].pose = ba_world;
  const auto ba_delta =
      keyframe::Compose(keyframe::Inverse(ba_before), ba_after);
  const auto independently_corrected_kf1 =
      keyframe::Compose(identity, ba_delta);
  std::vector<Landmark> no_points;
  keyframe::ApplyStereoPoseGraphCorrection(
      {0, 1}, {identity, independently_corrected_kf1}, legacy_frames,
      no_points);
  auto ordinary =
      FrameRecord(9, false, 1, ba_world, identity, identity, identity);
  const auto corrected = keyframe::ReadLegacyGeometryFrame(
      ordinary, ba_correction.target_epoch(), &ba_correction);
  Check(SamePose(corrected.world, legacy_frames[2].pose) &&
            SamePose(corrected.from_anchor, legacy_frames[2].from_anchor) &&
            !SamePose(corrected.from_anchor, identity),
        "Noncommuting ordinary world and frozen relation must match actual "
        "legacy Apply");
  GeometryFrameCache after_ba = ordinary;
  after_ba.coordinates.cache_epoch = corrected.epoch;
  after_ba.coordinates.world_cache = legacy_frames[2].pose;
  after_ba.source_anchor_pose =
      Pose(Vector3(1.2, -.5, .8), Vector3(-.4, .3, 1), -.43);
  after_ba.frozen_from_anchor = {corrected.epoch, legacy_frames[2].from_anchor};
  const auto after_ba_value =
      keyframe::ReadLegacyGeometryFrame(after_ba, corrected.epoch);
  const auto falsely_recomputed =
      keyframe::Compose(after_ba.coordinates.world_cache,
                        keyframe::Inverse(after_ba.source_anchor_pose));
  Check(
      SamePose(after_ba_value.world, legacy_frames[2].pose) &&
          SamePose(after_ba_value.from_anchor, legacy_frames[2].from_anchor) &&
          !SamePose(legacy_frames[2].from_anchor, falsely_recomputed),
      "Later anchor BA preserves the actual frozen relation and fixed world");
}

}  // namespace

int main() {
  try {
    ProposalRetainsGaugeCoveredAndDirectTailBranches();
    CacheReadsMatchUnchangedLegacyCorrectionExactly();
    SameEpochAndPhysicalIdentityPreserveTheirDifferentSemantics();
    FrameKindsAndSequentialMaterializationAreExplicit();
    ResolvedGeometrySurvivesHostChangesAndLaterAnchorBa();
    std::cout << "geometry cache compatibility passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
