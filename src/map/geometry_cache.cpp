#include "extras/vslam_keyframe_localization/geometry_cache.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace keyframe {
namespace {
bool IsValidPose(const CameraPose& pose) {
  return pose.translation.allFinite() && pose.rotation.allFinite() &&
         (pose.rotation.transpose() * pose.rotation - Matrix3::Identity())
                 .norm() <= 1e-6 &&
         std::abs(pose.rotation.determinant() - 1) <= 1e-6;
}

void RequireValidPose(const CameraPose& pose, const char* name) {
  if (!IsValidPose(pose))
    throw std::invalid_argument(std::string("Invalid ") + name + " pose");
}

void RequireEpoch(const MapCoordinateEpoch& epoch) {
  if (epoch.session == 0)
    throw std::invalid_argument("Geometry cache session must be nonzero");
}

void RequireEpochEqual(const MapCoordinateEpoch& first,
                       const MapCoordinateEpoch& second, const char* message) {
  if (first.session != second.session ||
      first.global_epoch != second.global_epoch)
    throw std::invalid_argument(message);
}

void AdmitRead(const MapCoordinateEpoch& source, MapCoordinateEpoch target,
               const GeometryCorrection* correction) {
  RequireEpoch(source);
  RequireEpoch(target);
  if (source.session != target.session)
    throw std::invalid_argument("Geometry cache sessions do not match");
  if (target.global_epoch < source.global_epoch)
    throw std::invalid_argument("Geometry cache is newer than requested epoch");
  if (correction)
    RequireEpochEqual(correction->target_epoch(), target,
                      "Geometry correction target does not match read target");
  if (source.global_epoch == target.global_epoch) return;
  if (!correction)
    throw std::invalid_argument("Stale geometry cache needs a correction");
  RequireEpochEqual(correction->base_epoch(), source,
                    "Geometry cache is not at correction base epoch");
  if (correction->target_epoch().global_epoch != source.global_epoch + 1)
    throw std::invalid_argument("Geometry correction must advance one epoch");
}

void ValidatePoint(const GeometryPointCache& cache) {
  if (cache.point_id < 0 || cache.last_seq == 0 || cache.revision == 0)
    throw std::invalid_argument("Geometry point metadata is invalid");
  const auto& coordinates = cache.coordinates;
  RequireEpoch(coordinates.cache_epoch);
  if (coordinates.anchor_id < -1 || !coordinates.graph_position.allFinite() ||
      !coordinates.world_cache.allFinite())
    throw std::invalid_argument("Geometry point coordinates are invalid");
  RequireValidPose(cache.source_host_pose, "source host");
}

void ValidateFrame(const GeometryFrameCache& cache) {
  if (cache.frame_id < 0 || cache.last_seq == 0 || cache.revision == 0)
    throw std::invalid_argument("Geometry frame metadata is invalid");
  const auto& coordinates = cache.coordinates;
  RequireEpoch(coordinates.cache_epoch);
  if (coordinates.anchor_id < 0 ||
      (cache.keyframe && coordinates.anchor_id != cache.frame_id) ||
      (!cache.keyframe && coordinates.anchor_id == cache.frame_id))
    throw std::invalid_argument("Geometry frame anchor metadata is invalid");
  RequireValidPose(coordinates.relative, "relative map");
  RequireValidPose(coordinates.world_cache, "cached world");
  RequireEpoch(cache.frozen_from_anchor.epoch);
  RequireEpochEqual(cache.frozen_from_anchor.epoch, coordinates.cache_epoch,
                    "Frozen relation epoch must match frame cache");
  RequireValidPose(cache.frozen_from_anchor.from_anchor,
                   "frozen anchor relation");
  RequireValidPose(cache.source_anchor_pose, "source anchor");
}
}  // namespace

GeometryPointValue ReadLegacyGeometryPoint(
    const GeometryPointCache& cache, MapCoordinateEpoch target_epoch,
    const GeometryCorrection* correction) {
  ValidatePoint(cache);
  AdmitRead(cache.coordinates.cache_epoch, target_epoch, correction);
  GeometryPointValue value;
  value.world = cache.coordinates.world_cache;
  value.anchor_id = cache.coordinates.anchor_id;
  value.live_anchor_pose = cache.source_host_pose;
  value.epoch = target_epoch;
  if (cache.coordinates.cache_epoch.global_epoch == target_epoch.global_epoch ||
      cache.coordinates.anchor_id < 0)
    return value;

  value.live_anchor_pose = correction->CorrectLiveAnchor(
      cache.coordinates.anchor_id, cache.source_host_pose);
  value.world =
      value.live_anchor_pose.Center() +
      value.live_anchor_pose.rotation.transpose() *
          cache.source_host_pose.Transform(cache.coordinates.world_cache);
  if (!value.world.allFinite())
    throw std::invalid_argument("Corrected geometry point is nonfinite");
  return value;
}

GeometryFrameValue ReadLegacyGeometryFrame(
    const GeometryFrameCache& cache, MapCoordinateEpoch target_epoch,
    const GeometryCorrection* correction) {
  ValidateFrame(cache);
  AdmitRead(cache.coordinates.cache_epoch, target_epoch, correction);
  GeometryFrameValue value;
  value.world = cache.coordinates.world_cache;
  value.from_anchor = cache.frozen_from_anchor.from_anchor;
  value.anchor_id = cache.coordinates.anchor_id;
  value.live_anchor_pose = cache.source_anchor_pose;
  value.epoch = target_epoch;
  if (cache.keyframe) value.live_anchor_pose = value.world;
  if (cache.coordinates.cache_epoch.global_epoch == target_epoch.global_epoch)
    return value;

  if (cache.keyframe) {
    value.world = correction->CorrectLiveAnchor(cache.frame_id,
                                                cache.coordinates.world_cache);
    value.from_anchor = CameraPose{};
    value.anchor_id = cache.frame_id;
    value.live_anchor_pose = value.world;
  } else {
    value.live_anchor_pose = correction->CorrectLiveAnchor(
        cache.coordinates.anchor_id, cache.source_anchor_pose);
    value.world = Compose(Compose(cache.coordinates.world_cache,
                                  Inverse(cache.source_anchor_pose)),
                          value.live_anchor_pose);
    value.from_anchor = Compose(value.world, Inverse(value.live_anchor_pose));
  }
  RequireValidPose(value.world, "corrected frame");
  RequireValidPose(value.from_anchor, "corrected frozen relation");
  RequireValidPose(value.live_anchor_pose, "corrected live anchor");
  return value;
}
}  // namespace keyframe
