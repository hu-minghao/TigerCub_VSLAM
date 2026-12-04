#include <limits>
#include <stdexcept>

#include "extras/vslam_keyframe_localization/geometry_store_internal.h"
#include "extras/vslam_keyframe_localization/observation_store_internal.h"
#include "extras/vslam_keyframe_localization/prepared_map_write_internal.h"

namespace keyframe {
LocalMapWriteLease::LocalMapWriteLease() : impl_(std::make_unique<Impl>()) {}
LocalMapWriteLease::~LocalMapWriteLease() = default;
uint64_t LocalMapWriteLease::sequence() const noexcept {
  return impl_->sequence;
}
MapCoordinateEpoch LocalMapWriteLease::epoch() const noexcept {
  return impl_->epoch;
}
size_t LocalMapWriteLease::point_write_count() const noexcept {
  return impl_->point_count;
}
size_t LocalMapWriteLease::frame_write_count() const noexcept {
  return impl_->frame_count;
}
size_t LocalMapWriteLease::observation_write_count() const noexcept {
  return impl_->observation_count;
}

PreparedMapWrite::PreparedMapWrite(GeometryOverlay& g, ObservationOverlay& o,
                                   LocalMapWriteBatch batch)
    : impl_(std::make_unique<Impl>()) {
  impl_->geometry = &g;
  impl_->observations = &o;
  impl_->owner_thread = g.impl_->owner_thread;
  if (std::this_thread::get_id() != impl_->owner_thread)
    throw std::logic_error("Paired map write used off owner thread");
  impl_->geometry_generation = g.impl_->generation;
  impl_->observation_generation = o.impl_->generation;
  Validate();
  if (batch.sequence == 0 || (batch.points.empty() && batch.frames.empty() &&
                              batch.observation_frames.empty()))
    throw std::invalid_argument(
        "Map write requires nonempty positive sequence batch");
  if (g.impl_->epoch.session != o.impl_->session)
    throw std::invalid_argument("Paired map sessions disagree");
  const auto max = std::numeric_limits<uint64_t>::max();
  if ((!batch.points.empty() || !batch.frames.empty()) &&
      g.impl_->generation == max)
    throw std::overflow_error("Geometry generation exhausted");
  if (!batch.observation_frames.empty() && o.impl_->generation == max)
    throw std::overflow_error("Observation generation exhausted");
  impl_->lease = std::shared_ptr<LocalMapWriteLease>(new LocalMapWriteLease);
  auto& s = *impl_->lease->impl_;
  s.sequence = batch.sequence;
  s.epoch = g.impl_->epoch;
  s.point_count = batch.points.size();
  s.frame_count = batch.frames.size();
  s.observation_count = batch.observation_frames.size();
  StageGeometry(batch);
  StageObservations(batch);
  CheckRoles();
}
PreparedMapWrite::~PreparedMapWrite() = default;
void PreparedMapWrite::Validate() const {
  if (impl_->closed) throw std::logic_error("Map write token is closed");
  if (std::this_thread::get_id() != impl_->owner_thread)
    throw std::logic_error("Paired map write used off owner thread");
  const auto& g = *impl_->geometry->impl_;
  const auto& o = *impl_->observations->impl_;
  if (g.sealed || g.generation != impl_->geometry_generation ||
      o.generation != impl_->observation_generation)
    throw std::logic_error("Paired map boundary is stale or sealed");
}
void PreparedMapWrite::CheckRoles() const {
  const auto& s = *impl_->lease->impl_;
  const auto& g = *impl_->geometry->impl_;
  const auto& o = *impl_->observations->impl_;
  for (const auto& entry : s.frames) {
    auto incoming = s.observations.raw.find(entry.first);
    auto current = o.frames.find(entry.first);
    if ((incoming != s.observations.raw.end() &&
         incoming->second->info().keyframe != entry.second->keyframe()) ||
        (current != o.frames.end() &&
         current->second->info().keyframe != entry.second->keyframe()))
      throw std::invalid_argument("Paired frame roles disagree");
  }
  for (const auto& entry : s.observations.raw) {
    auto current = g.frames.find(entry.first);
    if (current != g.frames.end() &&
        current->second->keyframe() != entry.second->info().keyframe)
      throw std::invalid_argument("Paired frame roles disagree");
  }
}
std::shared_ptr<const LocalMapWriteLease> PreparedMapWrite::Commit() {
  Validate();
  // All touched overflows were checked at preparation; validating both captured
  // generations proves they remain unchanged. No allocations or callbacks
  // below.
  InstallGeometry();
  InstallObservations();
  impl_->closed = true;
  return impl_->lease;
}
}  // namespace keyframe
