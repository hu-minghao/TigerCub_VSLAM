#include "extras/vslam_keyframe_localization/geometry_store.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "extras/vslam_keyframe_localization/geometry_store_internal.h"

namespace keyframe {
namespace {
void RequireEpoch(MapCoordinateEpoch epoch) {
  if (epoch.session == 0)
    throw std::invalid_argument("Geometry store session must be nonzero");
}

bool SameEpoch(MapCoordinateEpoch first, MapCoordinateEpoch second) {
  return first.session == second.session &&
         first.global_epoch == second.global_epoch;
}

template <typename Map>
std::vector<int> SortedIds(const Map& records) {
  std::vector<int> ids;
  ids.reserve(records.size());
  for (const auto& entry : records) ids.push_back(entry.first);
  std::sort(ids.begin(), ids.end());
  return ids;
}

void CheckReplacement(uint64_t seq, uint64_t revision, uint64_t old_seq,
                      uint64_t old_revision) {
  if (revision <= old_revision || seq < old_seq)
    throw std::invalid_argument("Geometry replacement stamp is not newer");
}
}  // namespace

GeometrySnapshot::GeometrySnapshot(std::shared_ptr<const Impl> impl)
    : impl_(std::move(impl)) {}
GeometrySnapshot::~GeometrySnapshot() = default;
MapCoordinateEpoch GeometrySnapshot::epoch() const noexcept {
  return impl_->epoch;
}
uint64_t GeometrySnapshot::watermark() const noexcept {
  return impl_->watermark;
}
size_t GeometrySnapshot::point_count() const noexcept {
  return impl_->points.size();
}
size_t GeometrySnapshot::frame_count() const noexcept {
  return impl_->frames.size();
}
std::vector<int> GeometrySnapshot::PointIdsForArchive() const {
  return SortedIds(impl_->points);
}
std::vector<int> GeometrySnapshot::FrameIdsForArchive() const {
  return SortedIds(impl_->frames);
}

GeometryArchiveBuilder::GeometryArchiveBuilder(MapCoordinateEpoch epoch)
    : impl_(std::make_unique<Impl>(epoch)) {
  RequireEpoch(epoch);
}
GeometryArchiveBuilder::~GeometryArchiveBuilder() = default;

void GeometryArchiveBuilder::PutPoint(GeometryPointRecord record) {
  if (!SameEpoch(record.epoch(), impl_->epoch))
    throw std::invalid_argument("Point belongs to another geometry epoch");
  const int id = record.id();
  const uint64_t seq = record.last_seq();
  auto found = impl_->points.find(id);
  std::shared_ptr<const GeometryPointRecord> staged =
      std::make_shared<GeometryPointRecord>(std::move(record));
  if (found != impl_->points.end()) {
    CheckReplacement(staged->last_seq(), staged->revision(),
                     found->second->last_seq(), found->second->revision());
    found->second = std::move(staged);
  } else {
    impl_->points.emplace(id, std::move(staged));
  }
  impl_->max_seq = std::max(impl_->max_seq, seq);
}

void GeometryArchiveBuilder::PutFrame(GeometryFrameRecord record) {
  if (!SameEpoch(record.epoch(), impl_->epoch))
    throw std::invalid_argument("Frame belongs to another geometry epoch");
  const int id = record.id();
  const uint64_t seq = record.last_seq();
  auto found = impl_->frames.find(id);
  std::shared_ptr<const GeometryFrameRecord> staged =
      std::make_shared<GeometryFrameRecord>(std::move(record));
  if (found != impl_->frames.end()) {
    if (staged->keyframe() != found->second->keyframe())
      throw std::invalid_argument("Geometry frame role cannot change");
    CheckReplacement(staged->last_seq(), staged->revision(),
                     found->second->last_seq(), found->second->revision());
    found->second = std::move(staged);
  } else {
    impl_->frames.emplace(id, std::move(staged));
  }
  impl_->max_seq = std::max(impl_->max_seq, seq);
}

std::shared_ptr<const GeometrySnapshot> GeometryArchiveBuilder::Freeze(
    uint64_t watermark) const {
  if (watermark < impl_->max_seq)
    throw std::invalid_argument("Snapshot watermark precedes a record");
  auto snapshot = std::make_shared<GeometrySnapshot::Impl>();
  snapshot->epoch = impl_->epoch;
  snapshot->watermark = watermark;
  snapshot->points = impl_->points;
  snapshot->frames = impl_->frames;
  return std::shared_ptr<const GeometrySnapshot>(
      new GeometrySnapshot(std::move(snapshot)));
}
}  // namespace keyframe
