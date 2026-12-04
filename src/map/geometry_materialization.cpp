#include <stdexcept>

#include "extras/vslam_keyframe_localization/geometry_pending_view.h"

namespace keyframe {
namespace {
void RequireBasis(const GraphCoordinateBasis& basis, int host,
                  MapCoordinateEpoch epoch) {
  if (basis.anchor_id != host || basis.epoch.session != epoch.session ||
      basis.epoch.global_epoch != epoch.global_epoch)
    throw std::invalid_argument("Materialization basis host/epoch mismatch");
}
}  // namespace

GeometryPointRecord PendingGeometryReadView::MaterializePoint(
    int id, std::optional<GraphCoordinateBasis> target_basis) const {
  auto cache = SelectPoint(id).cache_;
  const auto value = Point(id);
  if (value.anchor_id >= 0) {
    if (!target_basis)
      throw std::invalid_argument("Hosted materialization requires basis");
    RequireBasis(*target_basis, value.anchor_id, target_epoch());
    cache.coordinates = CaptureMapPoint(value.world, *target_basis);
  } else {
    if (target_basis)
      throw std::invalid_argument("Unhosted materialization forbids basis");
    cache.coordinates = CaptureUnhostedMapPoint(value.world, target_epoch());
  }
  cache.source_host_pose = value.live_anchor_pose;
  return GeometryPointRecord(cache, std::move(target_basis));
}

GeometryFrameRecord PendingGeometryReadView::MaterializeFrame(
    int id, GraphCoordinateBasis target_basis) const {
  auto cache = SelectFrame(id).cache_;
  const auto value = Frame(id);
  RequireBasis(target_basis, value.anchor_id, target_epoch());
  cache.coordinates = CaptureMapPose(value.world, target_basis);
  cache.frozen_from_anchor = {target_epoch(), value.from_anchor};
  cache.source_anchor_pose = value.live_anchor_pose;
  return GeometryFrameRecord(cache, std::move(target_basis));
}
}  // namespace keyframe
