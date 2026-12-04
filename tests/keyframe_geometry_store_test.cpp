#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "extras/vslam_keyframe_localization/geometry_store.h"

namespace {
using keyframe::CameraPose;
using keyframe::GeometryArchiveBuilder;
using keyframe::GeometryFrameCache;
using keyframe::GeometryFrameRecord;
using keyframe::GeometryOverlay;
using keyframe::GeometryPointCache;
using keyframe::GeometryPointRecord;
using keyframe::GeometryReadOperation;
using keyframe::GeometrySnapshot;
using keyframe::GraphCoordinateBasis;
using keyframe::MapCoordinateEpoch;
using keyframe::Vector3;

static_assert(!std::is_copy_constructible<GeometrySnapshot>::value,
              "Geometry roots are immutable unique values");
static_assert(!std::is_move_constructible<GeometrySnapshot>::value,
              "Geometry roots cannot transfer identity");
static_assert(!std::is_copy_constructible<GeometryOverlay>::value,
              "Mutable geometry overlays have one owner");
static_assert(std::is_copy_constructible<GeometryReadOperation>::value,
              "Read operations are value handles");

void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

template <typename Exception, typename Operation>
void Throws(Operation operation, const std::string& message) {
  try {
    operation();
  } catch (const Exception&) {
    return;
  }
  throw std::runtime_error(message);
}

CameraPose Pose(double x) {
  CameraPose pose;
  pose.translation.x() = x;
  return pose;
}

CameraPose RichPose(const Vector3& center, const Vector3& axis, double angle) {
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

bool SameEpoch(MapCoordinateEpoch first, MapCoordinateEpoch second) {
  return first.session == second.session &&
         first.global_epoch == second.global_epoch;
}

bool SameVector(const Vector3& first, const Vector3& second) {
  return (first.array() == second.array()).all();
}

GeometryPointRecord Point(int id, uint64_t seq, uint64_t revision,
                          MapCoordinateEpoch epoch, int anchor = -1,
                          double world_x = 0, double source_x = 0) {
  GeometryPointCache cache;
  cache.point_id = id;
  cache.last_seq = seq;
  cache.revision = revision;
  cache.coordinates.anchor_id = anchor;
  cache.coordinates.cache_epoch = epoch;
  cache.coordinates.graph_position = Vector3(world_x, 2, 3);
  cache.coordinates.world_cache = Vector3(world_x, 2, 3);
  cache.source_host_pose = Pose(source_x);
  std::optional<GraphCoordinateBasis> basis;
  if (anchor >= 0)
    basis = GraphCoordinateBasis{anchor, epoch, Pose(source_x + 1)};
  return GeometryPointRecord(std::move(cache), basis);
}

GeometryFrameRecord Frame(int id, int anchor, bool keyframe, uint64_t seq,
                          uint64_t revision, MapCoordinateEpoch epoch,
                          double world_x = 0, double basis_x = 0) {
  GeometryFrameCache cache;
  cache.frame_id = id;
  cache.last_seq = seq;
  cache.revision = revision;
  cache.keyframe = keyframe;
  cache.coordinates.anchor_id = anchor;
  cache.coordinates.cache_epoch = epoch;
  cache.coordinates.relative = Pose(world_x - basis_x);
  cache.coordinates.world_cache = Pose(world_x);
  cache.frozen_from_anchor.epoch = epoch;
  cache.frozen_from_anchor.from_anchor = Pose(world_x - basis_x);
  cache.source_anchor_pose = Pose(basis_x);
  return GeometryFrameRecord(
      std::move(cache),
      GraphCoordinateBasis{anchor, epoch, Pose(basis_x + .25)});
}

void RecordValuesAreIndependentAndValidated() {
  const MapCoordinateEpoch epoch{31, 8};
  const auto point = Point(2000000000, 5, 2, epoch, 7, 1, 9);
  Check(point.id() == 2000000000 && point.last_seq() == 5 &&
            point.revision() == 2 && point.epoch().session == 31,
        "Point metadata getters must retain their values");
  auto coordinates = point.coordinates();
  coordinates.world_cache.x() = -99;
  Check(point.coordinates().world_cache.x() == 1,
        "Point coordinate getter must return an independent value");
  Check(point.source_host_pose_at_capture().translation.x() == 9,
        "Stored source pose remains the capture value");
  Check(point.basis_at_capture()->graph_pose.translation.x() == 10,
        "Point basis getter must retain the captured basis value");
  const auto unhosted = Point(3, 1, 1, epoch);
  Check(!unhosted.basis_at_capture(), "Unhosted points have no graph basis");
  const auto frame = Frame(8, 7, false, 5, 2, epoch, 3, 1);
  Check(frame.id() == 8 && !frame.keyframe() &&
            frame.frozen_from_anchor().from_anchor.translation.x() == 2 &&
            frame.source_anchor_pose_at_capture().translation.x() == 1,
        "Frame values and capture relation are independently exposed");

  GeometryPointCache bad;
  bad.point_id = 4;
  bad.last_seq = 1;
  bad.revision = 1;
  bad.coordinates.anchor_id = 7;
  bad.coordinates.cache_epoch = epoch;
  Throws<std::invalid_argument>(
      [&] { (void)GeometryPointRecord(bad, std::nullopt); },
      "Hosted point without basis must reject");
  Throws<std::invalid_argument>(
      [&] {
        (void)GeometryPointRecord(bad,
                                  GraphCoordinateBasis{8, epoch, CameraPose{}});
      },
      "Mismatched point basis anchor must reject");
  auto invalid_source = bad;
  invalid_source.coordinates.anchor_id = -1;
  invalid_source.source_host_pose.rotation(0, 0) =
      std::numeric_limits<double>::quiet_NaN();
  Throws<std::invalid_argument>(
      [&] { (void)GeometryPointRecord(invalid_source, std::nullopt); },
      "Unused source pose is still validated at capture");
  auto bad_metadata = bad;
  bad_metadata.point_id = -1;
  Throws<std::invalid_argument>(
      [&] {
        (void)GeometryPointRecord(bad_metadata,
                                  GraphCoordinateBasis{7, epoch, CameraPose{}});
      },
      "Invalid object metadata must reject");
  auto bad_epoch = bad;
  bad_epoch.coordinates.cache_epoch.session = 0;
  Throws<std::invalid_argument>(
      [&] {
        (void)GeometryPointRecord(bad_epoch,
                                  GraphCoordinateBasis{7, epoch, CameraPose{}});
      },
      "Invalid cache epoch must reject");
  auto bad_basis_pose = GraphCoordinateBasis{7, epoch, CameraPose{}};
  bad_basis_pose.graph_pose.rotation(0, 0) = 2;
  auto valid_hosted = bad;
  Throws<std::invalid_argument>(
      [&] { (void)GeometryPointRecord(valid_hosted, bad_basis_pose); },
      "Invalid graph basis pose must reject through the legacy validator");
  auto invalid_frame = GeometryFrameCache{};
  invalid_frame.frame_id = 7;
  invalid_frame.last_seq = 1;
  invalid_frame.revision = 1;
  invalid_frame.keyframe = true;
  invalid_frame.coordinates.anchor_id = 7;
  invalid_frame.coordinates.cache_epoch = epoch;
  invalid_frame.frozen_from_anchor.epoch = epoch;
  invalid_frame.source_anchor_pose.rotation(0, 0) = 3;
  Throws<std::invalid_argument>(
      [&] {
        (void)GeometryFrameRecord(invalid_frame,
                                  GraphCoordinateBasis{7, epoch, CameraPose{}});
      },
      "Unused frame source pose remains validated");
}

void FullCaptureCoefficientsAreExactAndGetterValuesAreIndependent() {
  const MapCoordinateEpoch epoch{51, 12};
  const CameraPose point_source =
      RichPose(Vector3(.2, -1.3, 2.1), Vector3(1, 2, -.5), .43);
  const GraphCoordinateBasis point_basis{
      2, epoch, RichPose(Vector3(-.8, .7, 1.4), Vector3(-.3, 1, 2), -.61)};
  Check((point_source.rotation * point_basis.graph_pose.rotation -
         point_basis.graph_pose.rotation * point_source.rotation)
                .norm() > 1e-3,
        "Point fixture rotations must not commute");

  GeometryPointCache point_cache;
  point_cache.point_id = 73;
  point_cache.last_seq = 19;
  point_cache.revision = 6;
  point_cache.coordinates.anchor_id = 2;
  point_cache.coordinates.cache_epoch = epoch;
  point_cache.coordinates.graph_position = Vector3(.4, -2.2, 3.7);
  point_cache.coordinates.world_cache = Vector3(-1.1, 4.3, .8);
  point_cache.source_host_pose = point_source;
  const auto point = GeometryPointRecord(point_cache, point_basis);
  const auto point_coordinates = point.coordinates();
  const auto point_basis_value = point.basis_at_capture();
  Check(point.id() == 73 && point.last_seq() == 19 && point.revision() == 6 &&
            SameEpoch(point.epoch(), epoch) &&
            point_coordinates.anchor_id == 2 &&
            SameEpoch(point_coordinates.cache_epoch, epoch) &&
            SameVector(point_coordinates.graph_position,
                       point_cache.coordinates.graph_position) &&
            SameVector(point_coordinates.world_cache,
                       point_cache.coordinates.world_cache) &&
            point_basis_value && point_basis_value->anchor_id == 2 &&
            SameEpoch(point_basis_value->epoch, epoch) &&
            SamePose(point_basis_value->graph_pose, point_basis.graph_pose) &&
            SamePose(point.source_host_pose_at_capture(), point_source),
        "Point record must preserve every capture coefficient exactly");
  auto changed_point_coordinates = point.coordinates();
  changed_point_coordinates.graph_position.setZero();
  changed_point_coordinates.world_cache.setZero();
  auto changed_point_basis = point.basis_at_capture();
  changed_point_basis->graph_pose.rotation.setIdentity();
  changed_point_basis->graph_pose.translation.setZero();
  auto changed_point_source = point.source_host_pose_at_capture();
  changed_point_source.rotation.setIdentity();
  changed_point_source.translation.setZero();
  Check(SameVector(point.coordinates().graph_position,
                   point_cache.coordinates.graph_position) &&
            SameVector(point.coordinates().world_cache,
                       point_cache.coordinates.world_cache) &&
            SamePose(point.basis_at_capture()->graph_pose,
                     point_basis.graph_pose) &&
            SamePose(point.source_host_pose_at_capture(), point_source),
        "Point getters return independent copies of every coefficient");

  const CameraPose keyframe_source =
      RichPose(Vector3(1.2, -.4, 2.5), Vector3(.4, -1, 2), .37);
  const CameraPose keyframe_basis_pose =
      RichPose(Vector3(-.9, 1.1, .3), Vector3(2, .5, -1), -.54);
  Check((keyframe_source.rotation * keyframe_basis_pose.rotation -
         keyframe_basis_pose.rotation * keyframe_source.rotation)
                .norm() > 1e-3,
        "Keyframe fixture rotations must not commute");
  GeometryFrameCache keyframe_cache;
  keyframe_cache.frame_id = 2;
  keyframe_cache.last_seq = 20;
  keyframe_cache.revision = 7;
  keyframe_cache.keyframe = true;
  keyframe_cache.coordinates.anchor_id = 2;
  keyframe_cache.coordinates.cache_epoch = epoch;
  keyframe_cache.coordinates.relative =
      RichPose(Vector3(.3, .6, -1.8), Vector3(1, -.2, .7), .28);
  keyframe_cache.coordinates.world_cache = keyframe_source;
  keyframe_cache.frozen_from_anchor.epoch = epoch;
  keyframe_cache.frozen_from_anchor.from_anchor =
      RichPose(Vector3(-.1, 2, .9), Vector3(.2, 1, -.8), -.19);
  keyframe_cache.source_anchor_pose = keyframe_source;
  const GraphCoordinateBasis keyframe_basis{2, epoch, keyframe_basis_pose};
  const auto keyframe = GeometryFrameRecord(keyframe_cache, keyframe_basis);
  const auto keyframe_coordinates = keyframe.coordinates();
  const auto keyframe_frozen = keyframe.frozen_from_anchor();
  Check(keyframe.id() == 2 && keyframe.last_seq() == 20 &&
            keyframe.revision() == 7 && keyframe.keyframe() &&
            SameEpoch(keyframe.epoch(), epoch) &&
            keyframe_coordinates.anchor_id == 2 &&
            SameEpoch(keyframe_coordinates.cache_epoch, epoch) &&
            SamePose(keyframe_coordinates.relative,
                     keyframe_cache.coordinates.relative) &&
            SamePose(keyframe_coordinates.world_cache, keyframe_source) &&
            keyframe.basis_at_capture().anchor_id == 2 &&
            SameEpoch(keyframe.basis_at_capture().epoch, epoch) &&
            SamePose(keyframe.basis_at_capture().graph_pose,
                     keyframe_basis_pose) &&
            SameEpoch(keyframe_frozen.epoch, epoch) &&
            SamePose(keyframe_frozen.from_anchor,
                     keyframe_cache.frozen_from_anchor.from_anchor) &&
            SamePose(keyframe.source_anchor_pose_at_capture(), keyframe_source),
        "Keyframe record must preserve every capture coefficient exactly");
  auto changed_keyframe_coordinates = keyframe.coordinates();
  changed_keyframe_coordinates.relative.rotation.setIdentity();
  changed_keyframe_coordinates.world_cache.translation.setZero();
  auto changed_keyframe_basis = keyframe.basis_at_capture();
  changed_keyframe_basis.graph_pose.rotation.setIdentity();
  auto changed_keyframe_frozen = keyframe.frozen_from_anchor();
  changed_keyframe_frozen.from_anchor.translation.setZero();
  auto changed_keyframe_source = keyframe.source_anchor_pose_at_capture();
  changed_keyframe_source.rotation.setIdentity();
  Check(SamePose(keyframe.coordinates().relative,
                 keyframe_cache.coordinates.relative) &&
            SamePose(keyframe.coordinates().world_cache, keyframe_source) &&
            SamePose(keyframe.basis_at_capture().graph_pose,
                     keyframe_basis_pose) &&
            SamePose(keyframe.frozen_from_anchor().from_anchor,
                     keyframe_cache.frozen_from_anchor.from_anchor) &&
            SamePose(keyframe.source_anchor_pose_at_capture(), keyframe_source),
        "Keyframe getters return independent copies of every coefficient");

  const CameraPose ordinary_source =
      RichPose(Vector3(-1, 2.3, .6), Vector3(1, .7, -.4), -.32);
  const CameraPose ordinary_basis_pose =
      RichPose(Vector3(.8, -.2, 1.7), Vector3(-.3, 2, 1), .48);
  Check((ordinary_source.rotation * ordinary_basis_pose.rotation -
         ordinary_basis_pose.rotation * ordinary_source.rotation)
                .norm() > 1e-3,
        "Ordinary-frame fixture rotations must not commute");
  GeometryFrameCache ordinary_cache;
  ordinary_cache.frame_id = 9;
  ordinary_cache.last_seq = 21;
  ordinary_cache.revision = 8;
  ordinary_cache.keyframe = false;
  ordinary_cache.coordinates.anchor_id = 2;
  ordinary_cache.coordinates.cache_epoch = epoch;
  ordinary_cache.coordinates.relative =
      RichPose(Vector3(.5, -.9, 1.2), Vector3(2, -1, .3), .51);
  ordinary_cache.coordinates.world_cache =
      RichPose(Vector3(2.2, .4, -1.3), Vector3(.6, 1, 2), -.41);
  ordinary_cache.frozen_from_anchor.epoch = epoch;
  ordinary_cache.frozen_from_anchor.from_anchor =
      RichPose(Vector3(-.7, 1.6, 2.4), Vector3(1, 1.5, -.2), .22);
  ordinary_cache.source_anchor_pose = ordinary_source;
  const GraphCoordinateBasis ordinary_basis{2, epoch, ordinary_basis_pose};
  const auto ordinary = GeometryFrameRecord(ordinary_cache, ordinary_basis);
  Check(ordinary.id() == 9 && ordinary.last_seq() == 21 &&
            ordinary.revision() == 8 && !ordinary.keyframe() &&
            SameEpoch(ordinary.epoch(), epoch) &&
            ordinary.coordinates().anchor_id == 2 &&
            SameEpoch(ordinary.coordinates().cache_epoch, epoch) &&
            SamePose(ordinary.coordinates().relative,
                     ordinary_cache.coordinates.relative) &&
            SamePose(ordinary.coordinates().world_cache,
                     ordinary_cache.coordinates.world_cache) &&
            ordinary.basis_at_capture().anchor_id == 2 &&
            SameEpoch(ordinary.basis_at_capture().epoch, epoch) &&
            SamePose(ordinary.basis_at_capture().graph_pose,
                     ordinary_basis_pose) &&
            SameEpoch(ordinary.frozen_from_anchor().epoch, epoch) &&
            SamePose(ordinary.frozen_from_anchor().from_anchor,
                     ordinary_cache.frozen_from_anchor.from_anchor) &&
            SamePose(ordinary.source_anchor_pose_at_capture(), ordinary_source),
        "Ordinary frame retains complete world, basis and frozen values");
  auto changed_ordinary_coordinates = ordinary.coordinates();
  changed_ordinary_coordinates.relative.translation.setZero();
  changed_ordinary_coordinates.world_cache.rotation.setIdentity();
  auto changed_ordinary_basis = ordinary.basis_at_capture();
  changed_ordinary_basis.graph_pose.translation.setZero();
  auto changed_ordinary_frozen = ordinary.frozen_from_anchor();
  changed_ordinary_frozen.from_anchor.rotation.setIdentity();
  auto changed_ordinary_source = ordinary.source_anchor_pose_at_capture();
  changed_ordinary_source.translation.setZero();
  Check(SamePose(ordinary.coordinates().relative,
                 ordinary_cache.coordinates.relative) &&
            SamePose(ordinary.coordinates().world_cache,
                     ordinary_cache.coordinates.world_cache) &&
            SamePose(ordinary.basis_at_capture().graph_pose,
                     ordinary_basis_pose) &&
            SamePose(ordinary.frozen_from_anchor().from_anchor,
                     ordinary_cache.frozen_from_anchor.from_anchor) &&
            SamePose(ordinary.source_anchor_pose_at_capture(), ordinary_source),
        "Ordinary frame getters return independent full values");
}

void BuilderAndOverlayEnforceStampsAndReadOnlySnapshots() {
  const MapCoordinateEpoch epoch{31, 8};
  GeometryArchiveBuilder builder(epoch);
  builder.PutPoint(Point(4, 2, 1, epoch, -1, 1));
  builder.PutFrame(Frame(2, 2, true, 2, 1, epoch, 4));
  const auto root = builder.Freeze(2);
  Check(root->point_count() == 1 && root->frame_count() == 1 &&
            root->watermark() == 2,
        "Frozen snapshot reports its complete value counts and watermark");
  builder.PutPoint(Point(4, 3, 2, epoch, -1, 8));
  Check(root->PointIdsForArchive() == std::vector<int>{4} &&
            root->watermark() == 2,
        "Later builder writes cannot mutate an earlier snapshot");
  Throws<std::invalid_argument>([&] { (void)builder.Freeze(2); },
                                "Watermark below latest record must reject");
  Throws<std::invalid_argument>(
      [&] { builder.PutPoint(Point(4, 2, 3, epoch)); },
      "Decreasing sequence must reject replacement");
  Throws<std::invalid_argument>(
      [&] { builder.PutFrame(Frame(2, 3, false, 4, 2, epoch)); },
      "Valid ordinary replacement with a different role must reject");

  GeometryOverlay overlay(epoch);
  Check(overlay.generation() == 0, "New overlay generation starts at zero");
  overlay.PutPoint(Point(4, 2, 1, epoch, -1, 9));
  Check(overlay.generation() == 1 && overlay.retained_point_count() == 1,
        "Successful first put increments generation once");
  GeometryReadOperation operation(root, &overlay);
  Check(operation.PointRecord(4).coordinates().world_cache.x() == 9,
        "Equal logical stamps select the overlay value");
  overlay.PutPoint(Point(4, 3, 2, epoch, -1, 12));
  Throws<std::logic_error>([&] { (void)operation.PointRecord(4); },
                           "Every read rejects a stale borrowed operation");
  Throws<std::logic_error>([&] { (void)operation.epoch(); }, "Stale epoch");
  Throws<std::logic_error>([&] { (void)operation.FindPointRecord(99); },
                           "Stale missing point find");
  Throws<std::logic_error>([&] { (void)operation.FindFrameRecord(99); },
                           "Stale missing frame find");
  Throws<std::invalid_argument>(
      [&] { (void)GeometryReadOperation(root, nullptr).PointRecord(-1); },
      "Negative raw IDs must reject");
  Throws<std::out_of_range>(
      [&] { (void)GeometryReadOperation(root).PointRecord(100); },
      "Required missing records use out_of_range");
  Check(root->PointIdsForArchive() == std::vector<int>{4},
        "Sparse IDs are enumerated without max-ID allocation");

  GeometryArchiveBuilder newer_builder(epoch);
  newer_builder.PutPoint(Point(12, 4, 3, epoch, -1, 20));
  const auto newer_root = newer_builder.Freeze(4);
  GeometryOverlay older_overlay(epoch);
  older_overlay.PutPoint(Point(12, 3, 9, epoch, -1, 30));
  Check(GeometryReadOperation(newer_root, &older_overlay)
                .PointRecord(12)
                .coordinates()
                .world_cache.x() == 20,
        "Newer logical root record wins over an older overlay record");

  GeometryArchiveBuilder role_builder(epoch);
  role_builder.PutFrame(Frame(12, 12, true, 10, 1, epoch));
  const auto role_root = role_builder.Freeze(10);
  GeometryOverlay conflicting_role(epoch);
  conflicting_role.PutFrame(Frame(12, 13, false, 9, 1, epoch));
  Throws<std::invalid_argument>(
      [&] {
        (void)GeometryReadOperation(role_root, &conflicting_role)
            .FindFrameRecord(12);
      },
      "Cross-source frame role mismatch rejects even when root wins");

  GeometryArchiveBuilder ordinary_builder(epoch);
  ordinary_builder.PutFrame(Frame(20, 21, false, 5, 1, epoch, 6));
  const auto ordinary_root = ordinary_builder.Freeze(5);
  Throws<std::invalid_argument>(
      [&] { ordinary_builder.PutFrame(Frame(20, 20, true, 6, 2, epoch, 9)); },
      "A valid keyframe replacement cannot change an ordinary frame role");
  const auto ordinary_after_rejection =
      GeometryReadOperation(ordinary_builder.Freeze(5)).FrameRecord(20);
  Check(
      !ordinary_after_rejection.keyframe() &&
          ordinary_after_rejection.coordinates().world_cache.translation.x() ==
              6 &&
          !GeometryReadOperation(ordinary_root).FrameRecord(20).keyframe(),
      "Builder accepts the ordinary control and preserves it after role error");

  GeometryOverlay role_overlay(epoch);
  role_overlay.PutFrame(Frame(30, 31, false, 7, 1, epoch, 12));
  const uint64_t role_generation = role_overlay.generation();
  Throws<std::invalid_argument>(
      [&] { role_overlay.PutFrame(Frame(30, 30, true, 8, 2, epoch, 15)); },
      "Overlay rejects a valid opposite-role replacement");
  Throws<std::invalid_argument>(
      [&] { role_overlay.PutFrame(Frame(30, 31, false, 8, 1, epoch, 15)); },
      "Overlay rejects a strict-revision violation");
  Check(role_overlay.generation() == role_generation &&
            role_overlay.retained_frame_count() == 1,
        "Failed role and revision writes preserve overlay generation and size");
  GeometryArchiveBuilder role_overlay_root_builder(epoch);
  const auto role_overlay_root = role_overlay_root_builder.Freeze(0);
  const auto preserved_ordinary =
      GeometryReadOperation(role_overlay_root, &role_overlay).FrameRecord(30);
  Check(!preserved_ordinary.keyframe() &&
            preserved_ordinary.coordinates().world_cache.translation.x() == 12,
        "Overlay keeps its valid ordinary control after rejected writes");
}
}  // namespace

int main() {
  try {
    RecordValuesAreIndependentAndValidated();
    FullCaptureCoefficientsAreExactAndGetterValuesAreIndependent();
    BuilderAndOverlayEnforceStampsAndReadOnlySnapshots();
    std::cout << "Geometry store tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
