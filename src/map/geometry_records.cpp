#include "extras/vslam_keyframe_localization/geometry_records.h"

#include <stdexcept>
#include <utility>

namespace keyframe {
namespace {
bool SameEpoch(MapCoordinateEpoch first, MapCoordinateEpoch second) {
  return first.session == second.session &&
         first.global_epoch == second.global_epoch;
}

void ValidateBasis(const GraphCoordinateBasis& basis,
                   const MapCoordinateEpoch& epoch, int anchor_id) {
  if (basis.anchor_id != anchor_id || !SameEpoch(basis.epoch, epoch))
    throw std::invalid_argument("Geometry capture basis metadata mismatch");
}
}  // namespace

GeometryPointRecord::GeometryPointRecord(
    GeometryPointCache cache,
    std::optional<GraphCoordinateBasis> basis_at_capture)
    : cache_(std::move(cache)), basis_at_capture_(std::move(basis_at_capture)) {
  (void)ReadLegacyGeometryPoint(cache_, cache_.coordinates.cache_epoch);
  const int anchor_id = cache_.coordinates.anchor_id;
  if (anchor_id < 0) {
    if (basis_at_capture_)
      throw std::invalid_argument("Unhosted point cannot have a graph basis");
    return;
  }
  if (!basis_at_capture_)
    throw std::invalid_argument("Hosted point requires a graph basis");
  ValidateBasis(*basis_at_capture_, cache_.coordinates.cache_epoch, anchor_id);
  auto validation_cache = cache_;
  validation_cache.source_host_pose = basis_at_capture_->graph_pose;
  (void)ReadLegacyGeometryPoint(validation_cache,
                                cache_.coordinates.cache_epoch);
}

int GeometryPointRecord::id() const noexcept { return cache_.point_id; }
uint64_t GeometryPointRecord::last_seq() const noexcept {
  return cache_.last_seq;
}
uint64_t GeometryPointRecord::revision() const noexcept {
  return cache_.revision;
}
MapCoordinateEpoch GeometryPointRecord::epoch() const noexcept {
  return cache_.coordinates.cache_epoch;
}
MapPointCoordinates GeometryPointRecord::coordinates() const {
  return cache_.coordinates;
}
std::optional<GraphCoordinateBasis> GeometryPointRecord::basis_at_capture()
    const {
  return basis_at_capture_;
}
CameraPose GeometryPointRecord::source_host_pose_at_capture() const {
  return cache_.source_host_pose;
}

GeometryFrameRecord::GeometryFrameRecord(GeometryFrameCache cache,
                                         GraphCoordinateBasis basis_at_capture)
    : cache_(std::move(cache)), basis_at_capture_(std::move(basis_at_capture)) {
  (void)ReadLegacyGeometryFrame(cache_, cache_.coordinates.cache_epoch);
  ValidateBasis(basis_at_capture_, cache_.coordinates.cache_epoch,
                cache_.coordinates.anchor_id);
  auto validation_cache = cache_;
  validation_cache.source_anchor_pose = basis_at_capture_.graph_pose;
  (void)ReadLegacyGeometryFrame(validation_cache,
                                cache_.coordinates.cache_epoch);
}

int GeometryFrameRecord::id() const noexcept { return cache_.frame_id; }
uint64_t GeometryFrameRecord::last_seq() const noexcept {
  return cache_.last_seq;
}
uint64_t GeometryFrameRecord::revision() const noexcept {
  return cache_.revision;
}
MapCoordinateEpoch GeometryFrameRecord::epoch() const noexcept {
  return cache_.coordinates.cache_epoch;
}
bool GeometryFrameRecord::keyframe() const noexcept { return cache_.keyframe; }
MapPoseCoordinates GeometryFrameRecord::coordinates() const {
  return cache_.coordinates;
}
GraphCoordinateBasis GeometryFrameRecord::basis_at_capture() const {
  return basis_at_capture_;
}
FrozenAnchorRelation GeometryFrameRecord::frozen_from_anchor() const {
  return cache_.frozen_from_anchor;
}
CameraPose GeometryFrameRecord::source_anchor_pose_at_capture() const {
  return cache_.source_anchor_pose;
}
}  // namespace keyframe
