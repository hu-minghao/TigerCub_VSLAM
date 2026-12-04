#include "extras/vslam_keyframe_localization/map_coordinates.h"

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

void ValidateEpoch(const MapCoordinateEpoch& epoch) {
  if (epoch.session == 0)
    throw std::invalid_argument("Map coordinate session must be nonzero");
}

void ValidatePose(const CameraPose& pose, const char* name) {
  if (!IsValidPose(pose))
    throw std::invalid_argument(std::string("Invalid ") + name + " pose");
}

void ValidateBasis(const GraphCoordinateBasis& basis) {
  if (basis.anchor_id < 0)
    throw std::invalid_argument(
        "Graph coordinate anchor ID must be nonnegative");
  ValidateEpoch(basis.epoch);
  ValidatePose(basis.graph_pose, "graph basis");
}

void ValidateMapPose(const MapPoseCoordinates& value) {
  if (value.anchor_id < 0)
    throw std::invalid_argument("Map pose anchor ID must be nonnegative");
  ValidateEpoch(value.cache_epoch);
  ValidatePose(value.relative, "relative map");
  ValidatePose(value.world_cache, "cached world");
}

void ValidateMapPoint(const MapPointCoordinates& value) {
  if (value.anchor_id < -1)
    throw std::invalid_argument("Map point anchor ID must be at least -1");
  ValidateEpoch(value.cache_epoch);
  if (!value.graph_position.allFinite() || !value.world_cache.allFinite())
    throw std::invalid_argument("Map point coordinates must be finite");
}

void ValidateEpochRelation(const MapCoordinateEpoch& value_epoch,
                           const MapCoordinateEpoch& basis_epoch) {
  ValidateEpoch(value_epoch);
  ValidateEpoch(basis_epoch);
  if (value_epoch.session != basis_epoch.session)
    throw std::invalid_argument("Map coordinate sessions do not match");
  if (basis_epoch.global_epoch < value_epoch.global_epoch)
    throw std::invalid_argument("Graph coordinate epoch is older than value");
}
}  // namespace

MapPoseCoordinates CaptureMapPose(const CameraPose& world,
                                  const GraphCoordinateBasis& basis) {
  ValidatePose(world, "world");
  ValidateBasis(basis);
  MapPoseCoordinates value;
  value.anchor_id = basis.anchor_id;
  value.cache_epoch = basis.epoch;
  value.relative = Compose(world, Inverse(basis.graph_pose));
  value.world_cache = world;
  ValidatePose(value.relative, "relative map");
  return value;
}

CameraPose ResolveMapPose(const MapPoseCoordinates& value,
                          const GraphCoordinateBasis& basis) {
  ValidateMapPose(value);
  ValidateBasis(basis);
  ValidateEpochRelation(value.cache_epoch, basis.epoch);
  if (value.anchor_id != basis.anchor_id)
    throw std::invalid_argument("Map pose host does not match graph basis");
  if (value.cache_epoch.global_epoch == basis.epoch.global_epoch)
    return value.world_cache;
  const CameraPose world = Compose(value.relative, basis.graph_pose);
  ValidatePose(world, "resolved world");
  return world;
}

MapPointCoordinates CaptureMapPoint(const Vector3& world,
                                    const GraphCoordinateBasis& basis) {
  if (!world.allFinite())
    throw std::invalid_argument("World map point must be finite");
  ValidateBasis(basis);
  MapPointCoordinates value;
  value.anchor_id = basis.anchor_id;
  value.cache_epoch = basis.epoch;
  value.graph_position = basis.graph_pose.Transform(world);
  value.world_cache = world;
  if (!value.graph_position.allFinite())
    throw std::invalid_argument("Graph map point must be finite");
  return value;
}

MapPointCoordinates CaptureUnhostedMapPoint(const Vector3& world,
                                            MapCoordinateEpoch epoch) {
  ValidateEpoch(epoch);
  if (!world.allFinite())
    throw std::invalid_argument("World map point must be finite");
  MapPointCoordinates value;
  value.cache_epoch = epoch;
  value.world_cache = world;
  return value;
}

Vector3 ResolveMapPoint(const MapPointCoordinates& value,
                        const GraphCoordinateBasis& basis) {
  ValidateMapPoint(value);
  ValidateBasis(basis);
  ValidateEpochRelation(value.cache_epoch, basis.epoch);
  if (value.anchor_id >= 0 && value.anchor_id != basis.anchor_id)
    throw std::invalid_argument("Map point host does not match graph basis");
  if (value.cache_epoch.global_epoch == basis.epoch.global_epoch ||
      value.anchor_id == -1)
    return value.world_cache;
  const Vector3 world =
      Inverse(basis.graph_pose).Transform(value.graph_position);
  if (!world.allFinite())
    throw std::invalid_argument("Resolved world map point must be finite");
  return world;
}

MapPointCoordinates RehostMapPoint(const MapPointCoordinates& value,
                                   const GraphCoordinateBasis& previous_basis,
                                   const GraphCoordinateBasis& next_basis) {
  ValidateMapPoint(value);
  ValidateBasis(previous_basis);
  ValidateBasis(next_basis);
  if (previous_basis.epoch.session != next_basis.epoch.session ||
      previous_basis.epoch.global_epoch != next_basis.epoch.global_epoch)
    throw std::invalid_argument(
        "Rehost bases must have the same current epoch");
  const Vector3 world = ResolveMapPoint(value, previous_basis);
  return CaptureMapPoint(world, next_basis);
}

FrozenAnchorRelation CaptureFrozenAnchorRelation(
    const CameraPose& ordinary_world, const CameraPose& live_anchor_world,
    MapCoordinateEpoch epoch) {
  ValidateEpoch(epoch);
  ValidatePose(ordinary_world, "ordinary world");
  ValidatePose(live_anchor_world, "live anchor");
  FrozenAnchorRelation relation;
  relation.epoch = epoch;
  relation.from_anchor = Compose(ordinary_world, Inverse(live_anchor_world));
  ValidatePose(relation.from_anchor, "frozen anchor relation");
  return relation;
}
}  // namespace keyframe
