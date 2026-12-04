#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "extras/vslam_keyframe_localization/geometry_store.h"

namespace {
using keyframe::CameraPose;
using keyframe::FrozenGeometrySource;
using keyframe::GeometryArchiveBuilder;
using keyframe::GeometryFrameCache;
using keyframe::GeometryFrameRecord;
using keyframe::GeometryOverlay;
using keyframe::GeometryPointCache;
using keyframe::GeometryPointRecord;
using keyframe::GeometryReadOperation;
using keyframe::GraphCoordinateBasis;
using keyframe::MapCoordinateEpoch;
using keyframe::Vector3;

static_assert(!std::is_copy_constructible<GeometryOverlay>::value,
              "Mutable overlays cannot be copied");
static_assert(!std::is_move_constructible<GeometryOverlay>::value,
              "Overlay identity must remain stable while borrowed");
static_assert(
    !std::is_copy_constructible<keyframe::PreparedGeometrySource>::value,
    "Prepared ownership tokens cannot be copied");
static_assert(!std::is_move_constructible<FrozenGeometrySource>::value,
              "Frozen source identity is stable");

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
                          MapCoordinateEpoch epoch, double world_x,
                          double capture_host_x) {
  GeometryPointCache cache;
  cache.point_id = id;
  cache.last_seq = seq;
  cache.revision = revision;
  cache.coordinates.anchor_id = 2;
  cache.coordinates.cache_epoch = epoch;
  cache.coordinates.graph_position = Vector3(world_x, 1, 2);
  cache.coordinates.world_cache = Vector3(world_x, 1, 2);
  cache.source_host_pose = Pose(capture_host_x);
  return GeometryPointRecord(std::move(cache),
                             GraphCoordinateBasis{2, epoch, Pose(-3)});
}

GeometryFrameRecord Keyframe(uint64_t seq, uint64_t revision,
                             MapCoordinateEpoch epoch, double world_x) {
  GeometryFrameCache cache;
  cache.frame_id = 2;
  cache.last_seq = seq;
  cache.revision = revision;
  cache.keyframe = true;
  cache.coordinates.anchor_id = 2;
  cache.coordinates.cache_epoch = epoch;
  cache.coordinates.relative = Pose(0);
  cache.coordinates.world_cache = Pose(world_x);
  cache.frozen_from_anchor.epoch = epoch;
  cache.frozen_from_anchor.from_anchor = Pose(0);
  cache.source_anchor_pose = Pose(world_x);
  return GeometryFrameRecord(std::move(cache),
                             GraphCoordinateBasis{2, epoch, Pose(-8)});
}

void SealTransfersWholeOwnerAndInvalidatesBorrowers() {
  const MapCoordinateEpoch epoch{47, 3};
  std::shared_ptr<const keyframe::FrozenGeometrySource> source;
  std::optional<GeometryPointRecord> returned_point;
  std::optional<GeometryFrameRecord> returned_frame;
  {
    {
      GeometryArchiveBuilder builder(epoch);
      builder.PutFrame(Keyframe(1, 1, epoch, 1));
      builder.PutPoint(Point(8, 1, 1, epoch, 6, .5));
      auto root = builder.Freeze(1);
      auto owner = std::make_unique<GeometryOverlay>(epoch);
      auto* retained_alias = owner.get();
      owner->PutFrame(Keyframe(3, 2, epoch, 4));
      owner->PutPoint(Point(100, 3, 1, epoch, 9, 2));
      GeometryReadOperation borrowed(root, owner.get());
      keyframe::PreparedGeometrySource prepared(root, *owner, 3);
      {
        auto preview = prepared.Preview();
        Check(
            preview.FrameRecord(2).coordinates().world_cache.translation.x() ==
                    4 &&
                preview.PointRecord(8)
                        .source_host_pose_at_capture()
                        .translation.x() == .5,
            "Preview sees latest host geometry without rewriting capture pose");
      }

      auto wrong_owner = std::make_unique<GeometryOverlay>(epoch);
      Throws<std::invalid_argument>([&] { (void)prepared.Seal(wrong_owner); },
                                    "Seal rejects a different unique owner");
      Check(owner && wrong_owner && owner->generation() == 2,
            "Wrong-owner failure preserves both owners and their contents");
      source = prepared.Seal(owner);
      Check(!owner && source->watermark() == 3 &&
                source->epoch().global_epoch == 3,
            "Successful seal consumes the exact overlay owner");
      Throws<std::logic_error>([&] { (void)prepared.Preview(); },
                               "Closed token preview must reject");
      Throws<std::logic_error>([&] { (void)prepared.Seal(owner); },
                               "A second seal on a closed token must reject");
      Throws<std::logic_error>([&] { (void)borrowed.epoch(); },
                               "Stale borrowed epoch query must reject");
      Throws<std::logic_error>(
          [&] { (void)borrowed.FindPointRecord(8); },
          "Stale borrowed optional point query must reject");
      Throws<std::logic_error>(
          [&] { (void)borrowed.FindFrameRecord(2); },
          "Stale borrowed optional frame query must reject");
      Throws<std::logic_error>([&] { (void)borrowed.PointRecord(8); },
                               "Borrowed reads reject the sealed overlay");
      Throws<std::logic_error>(
          [&] { retained_alias->PutPoint(Point(200, 4, 1, epoch, 1, 1)); },
          "Retained mutable aliases cannot write after seal");
      Check(source->PointIdsForArchive() == std::vector<int>({8, 100}) &&
                source->FrameIdsForArchive() == std::vector<int>{2},
            "Frozen archive enumeration is sorted root/overlay ID union");
    }
  }
  {
    GeometryReadOperation frozen(source);
    const auto source_frame = frozen.FrameRecord(2);
    const auto source_point = frozen.PointRecord(8);
    Check(
        SameEpoch(frozen.epoch(), epoch) && source_frame.id() == 2 &&
            source_frame.last_seq() == 3 && source_frame.revision() == 2 &&
            source_frame.keyframe() && SameEpoch(source_frame.epoch(), epoch) &&
            source_frame.coordinates().anchor_id == 2 &&
            SameEpoch(source_frame.coordinates().cache_epoch, epoch) &&
            SamePose(source_frame.coordinates().relative, Pose(0)) &&
            SamePose(source_frame.coordinates().world_cache, Pose(4)) &&
            source_frame.basis_at_capture().anchor_id == 2 &&
            SameEpoch(source_frame.basis_at_capture().epoch, epoch) &&
            SamePose(source_frame.basis_at_capture().graph_pose, Pose(-8)) &&
            SameEpoch(source_frame.frozen_from_anchor().epoch, epoch) &&
            SamePose(source_frame.frozen_from_anchor().from_anchor, Pose(0)) &&
            SamePose(source_frame.source_anchor_pose_at_capture(), Pose(4)) &&
            source_point.id() == 8 && source_point.last_seq() == 1 &&
            source_point.revision() == 1 &&
            SameEpoch(source_point.epoch(), epoch) &&
            source_point.coordinates().anchor_id == 2 &&
            SameEpoch(source_point.coordinates().cache_epoch, epoch) &&
            SameVector(source_point.coordinates().graph_position,
                       Vector3(6, 1, 2)) &&
            SameVector(source_point.coordinates().world_cache,
                       Vector3(6, 1, 2)) &&
            source_point.basis_at_capture()->anchor_id == 2 &&
            SameEpoch(source_point.basis_at_capture()->epoch, epoch) &&
            SamePose(source_point.basis_at_capture()->graph_pose, Pose(-3)) &&
            SamePose(source_point.source_host_pose_at_capture(), Pose(.5)),
        "Frozen source remains readable after every external root/token dies");
    returned_point = source_point;
    returned_frame = source_frame;
  }
  source.reset();
  Check(
      returned_point && returned_point->id() == 8 &&
          returned_point->last_seq() == 1 && returned_point->revision() == 1 &&
          SameEpoch(returned_point->epoch(), epoch) &&
          returned_point->coordinates().anchor_id == 2 &&
          SameEpoch(returned_point->coordinates().cache_epoch, epoch) &&
          SameVector(returned_point->coordinates().graph_position,
                     Vector3(6, 1, 2)) &&
          SameVector(returned_point->coordinates().world_cache,
                     Vector3(6, 1, 2)) &&
          returned_point->basis_at_capture()->anchor_id == 2 &&
          SameEpoch(returned_point->basis_at_capture()->epoch, epoch) &&
          SamePose(returned_point->basis_at_capture()->graph_pose, Pose(-3)) &&
          SamePose(returned_point->source_host_pose_at_capture(), Pose(.5)),
      "Point value survives source, operation, builder, and root scopes");
  Check(
      returned_frame && returned_frame->id() == 2 &&
          returned_frame->last_seq() == 3 && returned_frame->revision() == 2 &&
          returned_frame->keyframe() &&
          SameEpoch(returned_frame->epoch(), epoch) &&
          returned_frame->coordinates().anchor_id == 2 &&
          SameEpoch(returned_frame->coordinates().cache_epoch, epoch) &&
          SamePose(returned_frame->coordinates().relative, Pose(0)) &&
          SamePose(returned_frame->coordinates().world_cache, Pose(4)) &&
          returned_frame->basis_at_capture().anchor_id == 2 &&
          SameEpoch(returned_frame->basis_at_capture().epoch, epoch) &&
          SamePose(returned_frame->basis_at_capture().graph_pose, Pose(-8)) &&
          SameEpoch(returned_frame->frozen_from_anchor().epoch, epoch) &&
          SamePose(returned_frame->frozen_from_anchor().from_anchor, Pose(0)) &&
          SamePose(returned_frame->source_anchor_pose_at_capture(), Pose(4)),
      "Frame value survives source and every frozen-operation scope");
}

void FailedPreparationAndStaleSealPreserveOwnership() {
  const MapCoordinateEpoch epoch{47, 4};
  GeometryArchiveBuilder builder(epoch);
  auto root = builder.Freeze(0);
  Throws<std::invalid_argument>([&] { GeometryOverlay invalid({0, 4}); },
                                "Zero-session overlay must reject");
  auto wrong_epoch_owner =
      std::make_unique<GeometryOverlay>(MapCoordinateEpoch{48, 4});
  Throws<std::invalid_argument>(
      [&] {
        keyframe::PreparedGeometrySource bad(root, *wrong_epoch_owner, 0);
      },
      "Mismatched root and overlay epochs must reject");

  auto same_root = builder.Freeze(0);
  auto incomplete_owner = std::make_unique<GeometryOverlay>(epoch);
  incomplete_owner->PutPoint(Point(1, 1, 1, epoch, 0, 0));
  Throws<std::invalid_argument>(
      [&] {
        keyframe::PreparedGeometrySource bad(same_root, *incomplete_owner, 0);
      },
      "Through sequence below overlay maximum must reject");
  auto owner = std::make_unique<GeometryOverlay>(epoch);
  keyframe::PreparedGeometrySource prepared(same_root, *owner, 0);
  owner->PutPoint(Point(7, 1, 1, epoch, 2, 0));
  Throws<std::logic_error>([&] { (void)prepared.Preview(); },
                           "Preview rejects stale generation");
  Throws<std::logic_error>([&] { (void)prepared.Seal(owner); },
                           "Seal rejects stale generation");
  Check(owner && owner->retained_point_count() == 1 && owner->generation() == 1,
        "Stale seal failure leaves owner and map intact");
}

void LargeSparseSourceUsesExplicitArchiveEnumeration() {
  const MapCoordinateEpoch epoch{47, 5};
  GeometryArchiveBuilder builder(epoch);
  auto root = builder.Freeze(0);
  auto owner = std::make_unique<GeometryOverlay>(epoch);
  for (int index = 0; index < 10000; ++index) {
    owner->PutPoint(Point(1000000000 + index * 3, 1, 1, epoch, index, 0));
  }
  keyframe::PreparedGeometrySource prepared(root, *owner, 1);
  auto source = prepared.Seal(owner);
  const auto ids = source->PointIdsForArchive();
  Check(
      ids.size() == 10000 && ids.front() == 1000000000 &&
          ids.back() == 1000029997 && source->FrameIdsForArchive().empty(),
      "Large sparse geometry remains ID-sized and enumerates only on request");
}

void EmptySourcesAndAdmissionGuardsAreExplicit() {
  Throws<std::invalid_argument>(
      [] {
        (void)GeometryReadOperation(
            std::shared_ptr<const keyframe::GeometrySnapshot>{});
      },
      "Null root admission must reject");
  Throws<std::invalid_argument>(
      [] {
        (void)GeometryReadOperation(
            std::shared_ptr<const FrozenGeometrySource>{});
      },
      "Null frozen source admission must reject");

  const MapCoordinateEpoch epoch{61, 3};
  GeometryArchiveBuilder builder(epoch);
  auto root = builder.Freeze(0);
  GeometryOverlay other_global({61, 4});
  GeometryOverlay other_session({62, 3});
  Throws<std::invalid_argument>(
      [&] { (void)GeometryReadOperation(root, &other_global); },
      "Same-session different-global root/overlay epochs must reject");
  Throws<std::invalid_argument>(
      [&] { (void)GeometryReadOperation(root, &other_session); },
      "Different-session root/overlay epochs must reject");
  Throws<std::invalid_argument>(
      [&] { keyframe::PreparedGeometrySource bad(root, other_global, 0); },
      "Prepared source rejects same-session different-global epoch");
  Throws<std::invalid_argument>(
      [&] { keyframe::PreparedGeometrySource bad(root, other_session, 0); },
      "Prepared source rejects different session");

  auto empty_owner = std::make_unique<GeometryOverlay>(epoch);
  Throws<std::invalid_argument>(
      [&] { keyframe::PreparedGeometrySource bad(nullptr, *empty_owner, 0); },
      "Prepared source rejects null root before consuming owner");
  Check(empty_owner && empty_owner->generation() == 0,
        "Null root rejection preserves empty owner");
  keyframe::PreparedGeometrySource prepared(root, *empty_owner, 0);
  std::optional<GeometryReadOperation> old_preview;
  {
    auto preview = prepared.Preview();
    Check(preview.epoch().session == 61 && preview.epoch().global_epoch == 3,
          "Empty prepared source has the root epoch");
    old_preview = preview;
  }
  auto source = prepared.Seal(empty_owner);
  Throws<std::logic_error>(
      [&] { (void)old_preview->epoch(); },
      "Old preview epoch query rejects after successful seal");
  Throws<std::logic_error>([&] { (void)old_preview->FindPointRecord(10); },
                           "Old preview FindPointRecord rejects after seal");
  Throws<std::logic_error>([&] { (void)old_preview->FindFrameRecord(10); },
                           "Old preview FindFrameRecord rejects after seal");
  Throws<std::logic_error>([&] { (void)prepared.Preview(); },
                           "Closed prepared token cannot preview again");
  Throws<std::logic_error>([&] { (void)prepared.Seal(empty_owner); },
                           "Closed prepared token cannot seal again");

  GeometryReadOperation frozen(source);
  Check(frozen.epoch().session == 61 && frozen.epoch().global_epoch == 3 &&
            source->watermark() == 0 && source->PointIdsForArchive().empty() &&
            source->FrameIdsForArchive().empty() &&
            !frozen.FindPointRecord(10) && !frozen.FindFrameRecord(10),
        "A valid empty source seals, reads and enumerates as empty");
}

void MissingFindsAndGenerationGuardsRejectAtEveryEntryPoint() {
  const MapCoordinateEpoch epoch{71, 6};
  GeometryArchiveBuilder builder(epoch);
  builder.PutPoint(Point(4, 1, 1, epoch, 2, .5));
  auto root = builder.Freeze(1);
  auto overlay = std::make_unique<GeometryOverlay>(epoch);
  keyframe::PreparedGeometrySource prepared(root, *overlay, 1);
  auto preview = prepared.Preview();
  Throws<std::out_of_range>([&] { (void)preview.FrameRecord(99); },
                            "Missing required frame uses out_of_range");
  Check(!preview.FindPointRecord(99) && !preview.FindFrameRecord(99),
        "Missing optional point and frame finds return empty before seal");
  auto source = prepared.Seal(overlay);
  Throws<std::logic_error>([&] { (void)preview.epoch(); },
                           "Stale preview epoch is guarded after seal");
  Throws<std::logic_error>([&] { (void)preview.FindPointRecord(99); },
                           "Stale preview point find is guarded after seal");
  Throws<std::logic_error>([&] { (void)preview.FindFrameRecord(99); },
                           "Stale preview frame find is guarded after seal");
  GeometryReadOperation frozen(source);
  Check(!frozen.FindPointRecord(99) && !frozen.FindFrameRecord(99),
        "Frozen optional finds report missing values without mutation");

  auto changed_overlay = std::make_unique<GeometryOverlay>(epoch);
  keyframe::PreparedGeometrySource stale_token(root, *changed_overlay, 1);
  changed_overlay->PutPoint(Point(8, 2, 1, epoch, 3, .5));
  Throws<std::logic_error>([&] { (void)stale_token.Preview(); },
                           "Stale token cannot rebind preview generation");
  Throws<std::logic_error>([&] { (void)stale_token.Seal(changed_overlay); },
                           "Stale token rejects seal before owner checks");
  Check(changed_overlay->generation() == 1 &&
            changed_overlay->retained_point_count() == 1,
        "Stale token failures preserve the live overlay");
}
}  // namespace

int main() {
  try {
    SealTransfersWholeOwnerAndInvalidatesBorrowers();
    FailedPreparationAndStaleSealPreserveOwnership();
    LargeSparseSourceUsesExplicitArchiveEnumeration();
    EmptySourcesAndAdmissionGuardsAreExplicit();
    MissingFindsAndGenerationGuardsRejectAtEveryEntryPoint();
    std::cout << "Geometry source tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
