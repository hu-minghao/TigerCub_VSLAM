#include <algorithm>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/geometry_store_internal.h"
#include "extras/vslam_keyframe_localization/prepared_map_write_internal.h"

namespace keyframe {
namespace {
template <class Record, class Map>
void StageRecord(Record record, Map& staging, const Map& current,
                 MapCoordinateEpoch epoch, uint64_t sequence) {
  if (record.epoch().session != epoch.session ||
      record.epoch().global_epoch != epoch.global_epoch ||
      record.last_seq() != sequence)
    throw std::invalid_argument("Geometry batch metadata mismatch");
  const auto old = current.find(record.id());
  if (old != current.end() && (record.revision() <= old->second->revision() ||
                               record.last_seq() < old->second->last_seq()))
    throw std::invalid_argument("Geometry batch replacement is stale");
  const int id = record.id();
  if (!staging.emplace(id, std::make_shared<const Record>(std::move(record)))
           .second)
    throw std::invalid_argument("Duplicate geometry batch ID");
}
template <class Map>
void Install(Map& current, Map& staging) noexcept {
  for (auto it = staging.begin(); it != staging.end();) {
    auto old = current.find(it->first);
    if (old == current.end()) {
      auto next = std::next(it);
      current.insert(staging.extract(it));
      it = next;
    } else {
      old->second.swap(it->second);
      ++it;
    }
  }
}
}  // namespace
void PreparedMapWrite::StageGeometry(LocalMapWriteBatch& batch) {
  auto& s = *impl_->lease->impl_;
  const auto& g = *impl_->geometry->impl_;
  s.old_points.reserve(batch.points.size());
  s.new_points.reserve(batch.points.size());
  s.old_frames.reserve(batch.frames.size());
  s.new_frames.reserve(batch.frames.size());
  for (auto& p : batch.points) {
    const int id = p.id();
    StageRecord(std::move(p), s.points, g.points, s.epoch, s.sequence);
    auto old = g.points.find(id);
    if (old != g.points.end()) s.old_points.push_back(old->second);
    s.new_points.push_back(s.points.at(id));
  }
  for (auto& f : batch.frames) {
    const int id = f.id();
    const auto old = g.frames.find(id);
    if (old != g.frames.end() && old->second->keyframe() != f.keyframe())
      throw std::invalid_argument("Geometry batch frame role changed");
    StageRecord(std::move(f), s.frames, g.frames, s.epoch, s.sequence);
    if (old != g.frames.end()) s.old_frames.push_back(old->second);
    s.new_frames.push_back(s.frames.at(id));
  }
}
void PreparedMapWrite::InstallGeometry() noexcept {
  auto& s = *impl_->lease->impl_;
  auto& g = *impl_->geometry->impl_;
  Install(g.points, s.points);
  Install(g.frames, s.frames);
  if (s.point_count || s.frame_count) {
    g.max_seq = std::max(g.max_seq, s.sequence);
    ++g.generation;
  }
}
}  // namespace keyframe
