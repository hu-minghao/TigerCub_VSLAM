#include "extras/vslam_keyframe_localization/geometry_pending_view.h"

#include <stdexcept>
#include <thread>
#include <tuple>

#include "extras/vslam_keyframe_localization/geometry_store_internal.h"

namespace keyframe {
namespace {
bool SameEpoch(MapCoordinateEpoch a, MapCoordinateEpoch b) {
  return a.session == b.session && a.global_epoch == b.global_epoch;
}
template <class Record>
bool CurrentWins(const Record& source, const Record& current) {
  return std::make_tuple(current.last_seq(), current.revision()) >=
         std::make_tuple(source.last_seq(), source.revision());
}
}  // namespace

PendingGeometryReadView::PendingGeometryReadView(
    GeometryReadOperation source,
    std::shared_ptr<const GeometryCorrection> correction,
    const GeometryOverlay* current)
    : source_(std::move(source)),
      correction_(std::move(correction)),
      current_(current) {
  if (!correction_ || !SameEpoch(source_.epoch(), correction_->base_epoch()))
    throw std::invalid_argument("Pending source must match correction base");
  if (current_) {
    if (!SameEpoch(current_->epoch(), target_epoch()))
      throw std::invalid_argument("Pending current epoch mismatch");
    current_generation_ = current_->generation();
  }
  CheckUsable();
}

MapCoordinateEpoch PendingGeometryReadView::target_epoch() const noexcept {
  return correction_->target_epoch();
}

void PendingGeometryReadView::CheckUsable() const {
  (void)source_.epoch();
  if (current_ &&
      (current_->impl_->sealed ||
       current_->impl_->owner_thread != std::this_thread::get_id() ||
       current_->generation() != current_generation_))
    throw std::logic_error("Pending current overlay is sealed or stale");
}

GeometryPointRecord PendingGeometryReadView::SelectPoint(int id) const {
  CheckUsable();
  auto source = source_.FindPointRecord(id);
  if (current_) {
    const auto found = current_->impl_->points.find(id);
    if (found != current_->impl_->points.end() &&
        (!source || CurrentWins(*source, *found->second)))
      return *found->second;
  }
  if (!source) throw std::out_of_range("Missing pending point");
  return *source;
}

GeometryFrameRecord PendingGeometryReadView::SelectFrame(int id) const {
  CheckUsable();
  auto source = source_.FindFrameRecord(id);
  if (current_) {
    const auto found = current_->impl_->frames.find(id);
    if (found != current_->impl_->frames.end()) {
      if (source && source->keyframe() != found->second->keyframe())
        throw std::invalid_argument("Pending frame role mismatch");
      if (!source || CurrentWins(*source, *found->second))
        return *found->second;
    }
  }
  if (!source) throw std::out_of_range("Missing pending frame");
  return *source;
}

CameraPose PendingGeometryReadView::SourceHost(int id) const {
  const auto record = source_.FindFrameRecord(id);
  if (!record || !record->keyframe())
    throw std::invalid_argument("Source host must be an existing keyframe");
  return record->cache_.coordinates.world_cache;
}

CameraPose PendingGeometryReadView::CurrentHost(int id) const {
  // Select only a KF: ordinary-frame lookup can never recurse through hosts.
  std::optional<GeometryFrameRecord> record;
  try {
    record = SelectFrame(id);
  } catch (const std::out_of_range&) {
    throw std::invalid_argument("Current host must exist");
  }
  if (!record->keyframe())
    throw std::invalid_argument("Current host must be a keyframe");
  return ReadLegacyGeometryFrame(record->cache_, target_epoch(),
                                 correction_.get())
      .world;
}

GeometryPointValue PendingGeometryReadView::Point(int id) const {
  auto cache = SelectPoint(id).cache_;
  const int host = cache.coordinates.anchor_id;
  if (!SameEpoch(cache.coordinates.cache_epoch, target_epoch()) && host >= 0)
    cache.source_host_pose = SourceHost(host);
  auto value =
      ReadLegacyGeometryPoint(cache, target_epoch(), correction_.get());
  if (host >= 0) value.live_anchor_pose = CurrentHost(host);
  return value;
}

GeometryFrameValue PendingGeometryReadView::Frame(int id) const {
  auto cache = SelectFrame(id).cache_;
  if (!cache.keyframe &&
      !SameEpoch(cache.coordinates.cache_epoch, target_epoch()))
    cache.source_anchor_pose = SourceHost(cache.coordinates.anchor_id);
  auto value =
      ReadLegacyGeometryFrame(cache, target_epoch(), correction_.get());
  if (!cache.keyframe)
    value.live_anchor_pose = CurrentHost(cache.coordinates.anchor_id);
  return value;
}
}  // namespace keyframe
