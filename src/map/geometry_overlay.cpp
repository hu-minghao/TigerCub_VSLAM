#include <limits>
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

void CheckWritable(bool sealed, std::thread::id owner_thread,
                   uint64_t generation) {
  if (sealed) throw std::logic_error("Geometry overlay is sealed");
  if (owner_thread != std::this_thread::get_id())
    throw std::logic_error("Borrowed geometry overlay used off owner thread");
  if (generation == std::numeric_limits<uint64_t>::max())
    throw std::overflow_error("Geometry overlay generation exhausted");
}

void CheckReplacement(uint64_t seq, uint64_t revision, uint64_t old_seq,
                      uint64_t old_revision) {
  if (revision <= old_revision || seq < old_seq)
    throw std::invalid_argument("Geometry replacement stamp is not newer");
}

template <typename Map>
void InsertStagedNode(Map* owner, typename Map::key_type id,
                      typename Map::mapped_type value) {
  Map staged;
  staged.emplace(id, std::move(value));
  auto node = staged.extract(id);
  const auto inserted = owner->insert(std::move(node));
  if (!inserted.inserted)
    throw std::logic_error("Geometry overlay node appeared during write");
}
}  // namespace

GeometryOverlay::GeometryOverlay(MapCoordinateEpoch epoch)
    : impl_(std::make_unique<Impl>(epoch)) {
  if (epoch.session == 0)
    throw std::invalid_argument("Geometry overlay session must be nonzero");
}
GeometryOverlay::~GeometryOverlay() = default;

void GeometryOverlay::PutPoint(GeometryPointRecord record) {
  CheckWritable(impl_->sealed, impl_->owner_thread, impl_->generation);
  if (!SameEpoch(record.epoch(), impl_->epoch))
    throw std::invalid_argument("Point belongs to another geometry epoch");
  const int id = record.id();
  const uint64_t seq = record.last_seq();
  auto found = impl_->points.find(id);
  auto staged = std::make_shared<GeometryPointRecord>(std::move(record));
  if (found != impl_->points.end()) {
    CheckReplacement(staged->last_seq(), staged->revision(),
                     found->second->last_seq(), found->second->revision());
    found->second = std::move(staged);
  } else {
    InsertStagedNode(&impl_->points, id, std::move(staged));
  }
  impl_->max_seq = std::max(impl_->max_seq, seq);
  ++impl_->generation;
}

void GeometryOverlay::PutFrame(GeometryFrameRecord record) {
  CheckWritable(impl_->sealed, impl_->owner_thread, impl_->generation);
  if (!SameEpoch(record.epoch(), impl_->epoch))
    throw std::invalid_argument("Frame belongs to another geometry epoch");
  const int id = record.id();
  const uint64_t seq = record.last_seq();
  auto found = impl_->frames.find(id);
  auto staged = std::make_shared<GeometryFrameRecord>(std::move(record));
  if (found != impl_->frames.end()) {
    if (staged->keyframe() != found->second->keyframe())
      throw std::invalid_argument("Geometry frame role cannot change");
    CheckReplacement(staged->last_seq(), staged->revision(),
                     found->second->last_seq(), found->second->revision());
    found->second = std::move(staged);
  } else {
    InsertStagedNode(&impl_->frames, id, std::move(staged));
  }
  impl_->max_seq = std::max(impl_->max_seq, seq);
  ++impl_->generation;
}

MapCoordinateEpoch GeometryOverlay::epoch() const noexcept {
  return impl_->epoch;
}
uint64_t GeometryOverlay::generation() const noexcept {
  return impl_->generation;
}
size_t GeometryOverlay::retained_point_count() const noexcept {
  return impl_->points.size();
}
size_t GeometryOverlay::retained_frame_count() const noexcept {
  return impl_->frames.size();
}
}  // namespace keyframe
