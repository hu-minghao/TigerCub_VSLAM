#include <algorithm>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/geometry_store.h"
#include "extras/vslam_keyframe_localization/geometry_store_internal.h"

namespace keyframe {
namespace {
bool SameEpoch(MapCoordinateEpoch first, MapCoordinateEpoch second) {
  return first.session == second.session &&
         first.global_epoch == second.global_epoch;
}

template <typename Map>
void AppendIds(const Map& map, std::vector<int>* ids) {
  ids->reserve(ids->size() + map.size());
  for (const auto& entry : map) ids->push_back(entry.first);
}

void SortUnique(std::vector<int>* ids) {
  std::sort(ids->begin(), ids->end());
  ids->erase(std::unique(ids->begin(), ids->end()), ids->end());
}
}  // namespace

FrozenGeometrySource::FrozenGeometrySource(
    std::shared_ptr<const GeometrySnapshot> root, uint64_t watermark)
    : impl_(std::make_unique<Impl>(std::move(root), watermark)) {}
FrozenGeometrySource::~FrozenGeometrySource() = default;
MapCoordinateEpoch FrozenGeometrySource::epoch() const noexcept {
  return impl_->root->epoch();
}
uint64_t FrozenGeometrySource::watermark() const noexcept {
  return impl_->watermark;
}
std::vector<int> FrozenGeometrySource::PointIdsForArchive() const {
  std::vector<int> ids;
  AppendIds(impl_->root->impl_->points, &ids);
  if (impl_->overlay) AppendIds(impl_->overlay->impl_->points, &ids);
  SortUnique(&ids);
  return ids;
}
std::vector<int> FrozenGeometrySource::FrameIdsForArchive() const {
  std::vector<int> ids;
  AppendIds(impl_->root->impl_->frames, &ids);
  if (impl_->overlay) AppendIds(impl_->overlay->impl_->frames, &ids);
  SortUnique(&ids);
  return ids;
}

PreparedGeometrySource::PreparedGeometrySource(
    std::shared_ptr<const GeometrySnapshot> root, GeometryOverlay& overlay,
    uint64_t through_seq)
    : impl_(std::make_unique<Impl>()) {
  if (!root) throw std::invalid_argument("Geometry root cannot be null");
  if (overlay.impl_->sealed)
    throw std::logic_error("Cannot prepare a sealed geometry overlay");
  if (overlay.impl_->owner_thread != std::this_thread::get_id())
    throw std::logic_error("Geometry overlay prepared off owner thread");
  if (!SameEpoch(root->epoch(), overlay.epoch()))
    throw std::invalid_argument("Geometry root and overlay epochs differ");
  if (through_seq < root->watermark() || through_seq < overlay.impl_->max_seq)
    throw std::invalid_argument("Geometry source watermark is incomplete");

  auto destination = std::shared_ptr<FrozenGeometrySource>(
      new FrozenGeometrySource(root, through_seq));
  impl_->root = std::move(root);
  impl_->overlay = &overlay;
  impl_->generation = overlay.impl_->generation;
  impl_->destination = std::move(destination);
}

PreparedGeometrySource::~PreparedGeometrySource() = default;

GeometryReadOperation PreparedGeometrySource::Preview() const {
  if (impl_->closed)
    throw std::logic_error("Prepared geometry source is closed");
  if (!impl_->overlay || impl_->overlay->impl_->sealed ||
      impl_->overlay->impl_->generation != impl_->generation)
    throw std::logic_error("Prepared geometry source is stale");
  return GeometryReadOperation(impl_->root, impl_->overlay);
}

std::shared_ptr<const FrozenGeometrySource> PreparedGeometrySource::Seal(
    std::unique_ptr<GeometryOverlay>& overlay) {
  if (impl_->closed)
    throw std::logic_error("Prepared geometry source is closed");
  if (!impl_->overlay || overlay.get() != impl_->overlay)
    throw std::invalid_argument("Geometry overlay owner does not match token");
  auto& state = *impl_->overlay->impl_;
  if (state.sealed || state.generation != impl_->generation)
    throw std::logic_error("Prepared geometry source is stale");
  if (state.owner_thread != std::this_thread::get_id())
    throw std::logic_error("Geometry overlay sealed off owner thread");

  state.sealed = true;
  impl_->destination->impl_->overlay = std::move(overlay);
  impl_->closed = true;
  return impl_->destination;
}
}  // namespace keyframe
