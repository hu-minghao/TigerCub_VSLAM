#include <stdexcept>

#include "extras/vslam_keyframe_localization/geometry_store.h"
#include "extras/vslam_keyframe_localization/geometry_store_internal.h"

namespace keyframe {
namespace {
bool SameEpoch(MapCoordinateEpoch first, MapCoordinateEpoch second) {
  return first.session == second.session &&
         first.global_epoch == second.global_epoch;
}

bool OverlayWins(uint64_t overlay_seq, uint64_t overlay_revision,
                 uint64_t root_seq, uint64_t root_revision) {
  return overlay_seq > root_seq ||
         (overlay_seq == root_seq && overlay_revision >= root_revision);
}
}  // namespace

GeometryReadOperation::GeometryReadOperation(
    std::shared_ptr<const GeometrySnapshot> root,
    const GeometryOverlay* overlay)
    : root_(std::move(root)), overlay_(overlay) {
  if (!root_) throw std::invalid_argument("Geometry root cannot be null");
  if (overlay_) {
    if (!SameEpoch(root_->epoch(), overlay_->epoch()))
      throw std::invalid_argument("Geometry root and overlay epochs differ");
    if (overlay_->impl_->sealed)
      throw std::logic_error("Cannot borrow a sealed geometry overlay");
    if (overlay_->impl_->owner_thread != std::this_thread::get_id())
      throw std::logic_error("Geometry overlay borrowed off owner thread");
    generation_ = overlay_->generation();
  }
}

GeometryReadOperation::GeometryReadOperation(
    std::shared_ptr<const FrozenGeometrySource> source)
    : source_(std::move(source)), owned_source_(true) {
  if (!source_) throw std::invalid_argument("Frozen geometry source is null");
  root_ = source_->impl_->root;
  if (source_->impl_->overlay) {
    overlay_ = source_->impl_->overlay.get();
    generation_ = overlay_->generation();
  }
}

void GeometryReadOperation::CheckUsable() const {
  if (!root_) throw std::logic_error("Geometry operation has no root");
  if (!overlay_) return;
  const auto& state = *overlay_->impl_;
  if (state.owner_thread != std::this_thread::get_id() && !owned_source_)
    throw std::logic_error("Borrowed geometry operation used off owner thread");
  if (state.generation != generation_)
    throw std::logic_error("Geometry operation is stale");
  if (owned_source_) {
    if (!state.sealed)
      throw std::logic_error("Frozen geometry source is not sealed");
  } else if (state.sealed) {
    throw std::logic_error("Borrowed geometry overlay is sealed");
  }
}

MapCoordinateEpoch GeometryReadOperation::epoch() const {
  CheckUsable();
  return root_->epoch();
}

std::optional<GeometryPointRecord> GeometryReadOperation::FindPointRecord(
    int raw_point_id) const {
  CheckUsable();
  if (raw_point_id < 0)
    throw std::invalid_argument("Geometry point ID cannot be negative");
  const auto base = root_->impl_->points.find(raw_point_id);
  const bool has_base = base != root_->impl_->points.end();
  const GeometryPointRecord* local = nullptr;
  if (overlay_) {
    const auto found = overlay_->impl_->points.find(raw_point_id);
    if (found != overlay_->impl_->points.end()) local = found->second.get();
  }
  const bool has_local = local != nullptr;
  if (!has_base && !has_local) return std::nullopt;
  if (!has_local ||
      (has_base &&
       !OverlayWins(local->last_seq(), local->revision(),
                    base->second->last_seq(), base->second->revision())))
    return *base->second;
  return *local;
}

std::optional<GeometryFrameRecord> GeometryReadOperation::FindFrameRecord(
    int frame_id) const {
  CheckUsable();
  if (frame_id < 0)
    throw std::invalid_argument("Geometry frame ID cannot be negative");
  const auto base = root_->impl_->frames.find(frame_id);
  const GeometryFrameRecord* local = nullptr;
  if (overlay_) {
    const auto found = overlay_->impl_->frames.find(frame_id);
    if (found != overlay_->impl_->frames.end()) local = found->second.get();
  }
  const bool has_local = local != nullptr;
  const bool has_base = base != root_->impl_->frames.end();
  if (has_base && has_local && base->second->keyframe() != local->keyframe())
    throw std::invalid_argument("Geometry frame role differs across sources");
  if (!has_base && !has_local) return std::nullopt;
  if (!has_local ||
      (has_base &&
       !OverlayWins(local->last_seq(), local->revision(),
                    base->second->last_seq(), base->second->revision())))
    return *base->second;
  return *local;
}

GeometryPointRecord GeometryReadOperation::PointRecord(int raw_point_id) const {
  auto value = FindPointRecord(raw_point_id);
  if (!value) throw std::out_of_range("Geometry point is missing");
  return std::move(*value);
}

GeometryFrameRecord GeometryReadOperation::FrameRecord(int frame_id) const {
  auto value = FindFrameRecord(frame_id);
  if (!value) throw std::out_of_range("Geometry frame is missing");
  return std::move(*value);
}
}  // namespace keyframe
